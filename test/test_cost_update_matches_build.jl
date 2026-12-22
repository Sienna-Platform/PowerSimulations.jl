# An in-place cost update must leave the model as a fresh build at the same time would:
# same objective coefficients, same cost expressions and same block-offer link rows.

const _COST_EXPRESSIONS = (
    ProductionCostExpression,
    FuelCostExpression,
    StartUpCostExpression,
    ShutDownCostExpression,
    FixedCostExpression,
)

# The link rows hold the offset of the first breakpoint.
const _PWL_LINK_ROWS = (
    PiecewiseLinearBlockIncrementalOfferConstraint,
    PiecewiseLinearBlockDecrementalOfferConstraint,
    PiecewiseLinearBlockCostCurveConstraint,
)

# The width rows hold the block widths. Each key is (name, block, time step).
const _PWL_WIDTH_ROWS = (
    PiecewiseLinearBlockIncrementalWidthConstraint,
    PiecewiseLinearBlockDecrementalWidthConstraint,
    PiecewiseLinearBlockCostCurveWidthConstraint,
    ReserveOfferBlockWidthConstraint,
)

_named_terms(expr::JuMP.GenericQuadExpr) = _named_terms(expr.aff)
function _named_terms(expr::JuMP.GenericAffExpr)
    terms = Dict{String, Float64}(
        JuMP.name(v) => c for (c, v) in JuMP.linear_terms(expr) if !iszero(c))
    if !iszero(JuMP.constant(expr))
        terms["(constant)"] = JuMP.constant(expr)
    end
    return terms
end

function _row_terms(row::JuMP.ConstraintRef)
    terms = _named_terms(JuMP.jump_function(JuMP.constraint_object(row)))
    terms["(rhs)"] = JuMP.normalized_rhs(row)
    return terms
end

# Entries of `a` and `b` that differ, as readable strings.
function _term_mismatches(a::Dict, b::Dict, label)
    out = String[]
    for k in union(keys(a), keys(b))
        va, vb = get(a, k, 0.0), get(b, k, 0.0)
        isapprox(va, vb; rtol = 1e-8, atol = 1e-8) ||
            push!(out, "$(label) $(k): updated $(va), fresh build $(vb)")
    end
    return out
end

function _cost_mismatches(updated::DecisionModel, fresh::DecisionModel, ::Type{T}) where {T}
    out = _term_mismatches(
        _named_terms(JuMP.objective_function(PSI.get_jump_model(updated))),
        _named_terms(JuMP.objective_function(PSI.get_jump_model(fresh))),
        "objective",
    )
    c_up = PSI.get_optimization_container(updated)
    c_fr = PSI.get_optimization_container(fresh)
    for E in _COST_EXPRESSIONS
        PSI.has_container_key(c_fr, E, T) || continue
        e_up = PSI.get_expression(c_up, E, T)
        e_fr = PSI.get_expression(c_fr, E, T)
        for name in axes(e_fr, 1), t in axes(e_fr, 2)
            append!(
                out,
                _term_mismatches(
                    _named_terms(e_up[name, t]), _named_terms(e_fr[name, t]),
                    "$(E)[$(name), $(t)]"),
            )
        end
    end
    for C in _PWL_LINK_ROWS
        PSI.has_container_key(c_fr, C, T) || continue
        r_up = PSI.get_constraint(c_up, C, T)
        r_fr = PSI.get_constraint(c_fr, C, T)
        for name in axes(r_fr, 1), t in axes(r_fr, 2)
            # Only a device with an offer curve has a row.
            isassigned(r_fr, name, t) || continue
            append!(
                out,
                _term_mismatches(
                    _row_terms(r_up[name, t]), _row_terms(r_fr[name, t]),
                    "$(C)[$(name), $(t)]"),
            )
        end
    end
    for C in _PWL_WIDTH_ROWS
        PSI.has_container_key(c_fr, C, T) || continue
        r_up = PSI.get_constraint(c_up, C, T)
        r_fr = PSI.get_constraint(c_fr, C, T)
        for key in eachindex(r_fr)
            # A model that kept an older window's curve can lack a block of the new one.
            if !haskey(r_up.data, key)
                push!(out, "$(C)[$(key)]: missing in the updated model")
                continue
            end
            append!(
                out,
                _term_mismatches(
                    _row_terms(r_up[key]), _row_terms(r_fr[key]), "$(C)[$(key)]"),
            )
        end
    end
    return out
end

"""
Solve `make_model(sys; initial_time)` for two steps in place, then build it fresh at the
second window and return the cost mismatches between the two.
"""
function update_vs_fresh_build(make_model, sys, types::Type...)
    initial_times = collect(PSY.get_forecast_initial_times(sys))
    updated = make_model(sys; initial_time = first(initial_times))
    models = SimulationModels(; decision_models = [updated])
    sequence = SimulationSequence(;
        models = models, ini_cond_chronology = InterProblemChronology())
    sim = Simulation(; name = "cost_update", steps = 2, models = models,
        sequence = sequence, initial_time = first(initial_times),
        simulation_folder = mktempdir())
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    @test execute!(sim; in_memory = true) == PSI.RunStatus.SUCCESSFULLY_FINALIZED

    fresh = make_model(sys; initial_time = initial_times[2])
    @test build!(fresh; output_dir = mktempdir(), console_level = Logging.Error) ==
          PSI.ModelBuildStatus.BUILT
    return reduce(vcat, [_cost_mismatches(updated, fresh, T) for T in types])
end

function _mbc_model(sys; initial_time, multistart = false)
    template = PSI.get_template(build_generic_mbc_model(sys; multistart = multistart))
    return DecisionModel(template, sys; name = "UC", store_variable_names = true,
        optimizer = HiGHS_optimizer_small_gap, initial_time = initial_time)
end

_uc_model(sys; initial_time) = DecisionModel(
    test_template_unit_commitment(CopperPlateNetworkModel), sys; name = "UC",
    store_variable_names = true, optimizer = HiGHS_optimizer_small_gap,
    initial_time = initial_time)

# Each window and each time step moves the slopes and the middle breakpoint, so an update
# that keeps a value of the first window gives a mismatch.
function _set_plain_ts_cost_curve!(sys, unit)
    limits = PSY.get_active_power_limits(unit, u"NU")
    span = limits.max - limits.min
    ts = make_deterministic_ts(
        sys,
        "plain_cost_curve",
        PiecewiseStepData([limits.min, limits.min + 0.3 * span, limits.max], [20.0, 30.0]),
        (0.0, 0.001 * span, 0.01 * span),
        (0.0, 0.1, 1.0);
        override_min_x = limits.min,
        override_max_x = limits.max,
    )
    key = add_time_series!(sys, unit, ts)
    _set_plain_cost_curve!(unit, key)
    return
end

function _set_plain_cost_curve!(unit, key)
    cost = deepcopy(get_operation_cost(unit))
    PSY.set_variable_operation_cost!(
        cost, make_market_bid_ts_curve(key, nothing, IS.NaturalUnit()))
    set_operation_cost!(unit, cost)
    return
end

function _plain_dispatch_model(sys; initial_time)
    template = POM.PowerOperationsProblemTemplate(
        NetworkModel(CopperPlateNetworkModel; use_slacks = true))
    set_device_model!(template, ThermalStandard, ThermalBasicDispatch)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    return DecisionModel(template, sys; name = "ED", store_variable_names = true,
        optimizer = HiGHS_optimizer, initial_time = initial_time)
end

# Each thermal unit in `reserve` offers 2 blocks in the first window and, by default, 3 dearer
# blocks in the later windows, so an update that keeps the first window's offer mismatches.
function _add_window_reserve_offers!(sys, reserve;
    later = p -> PiecewiseStepData([0.0, 30.0, 60.0, 100.0], [p + 5, 1.5(p + 5), 2(p + 5)]),
)
    horizon_count = IS.get_horizon_count(
        PSY.get_forecast_horizon(sys), first(PSY.get_time_series_resolutions(sys)))
    initial_times = collect(PSY.get_forecast_initial_times(sys))
    units =
        [g for g in get_components(ThermalStandard, sys) if reserve in PSY.get_services(g)]
    for (i, g) in enumerate(units)
        energy_slope = PSY.get_proportional_term(
            PSY.get_value_curve(PSY.get_variable_operation_cost(get_operation_cost(g))),
        )
        set_operation_cost!(
            g,
            MarketBidCost(;
                minimum_energy_offer = LinearCurve(0.0),
                start_up = (hot = 0.0, warm = 0.0, cold = 0.0),
                shut_down = LinearCurve(0.0),
                incremental_offer_curves = make_market_bid_curve(
                    [0.0, get_max_active_power(g, u"NU")], [energy_slope], 0.0;
                    power_units = IS.NaturalUnit()),
            ),
        )
        p = 8.0 + 2.0 * i
        data = OrderedDict{DateTime, Vector{PiecewiseStepData}}()
        for (w, initial_time) in enumerate(initial_times)
            curve = if w == 1
                PiecewiseStepData([0.0, 50.0, 100.0], [p, 1.5p])
            else
                later(p)
            end
            data[initial_time] = fill(curve, horizon_count)
        end
        ts = Deterministic(;
            name = get_name(reserve),
            data = data,
            resolution = first(PSY.get_time_series_resolutions(sys)),
            interval = PSY.get_forecast_interval(sys),
        )
        PSY.set_service_bid!(sys, g, reserve, ts, IS.NaturalUnit())
    end
    return units
end

function _reserve_offer_template()
    template = POM.PowerOperationsProblemTemplate(
        NetworkModel(CopperPlateNetworkModel; use_slacks = true))
    set_device_model!(template, ThermalStandard, ThermalBasicUnitCommitment)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    set_service_model!(template, ServiceModel(OnlineReserve{ReserveUp}, RangeReserve))
    return template
end

@testset "Cost update matches a fresh build" begin
    @testset "Time-series offer at 5-minute resolution" begin
        sys = load_and_fix_system(PSITestSystems, "c_sys5_ed")
        unit = get_component(ThermalStandard, sys, "Park City")
        add_mbc!(sys, make_selector(ThermalStandard, "Park City"))
        set_operation_cost!(
            unit,
            to_market_bid_ts_cost(sys, unit, get_operation_cost(unit)),
        )
        @test isempty(update_vs_fresh_build(_mbc_model, sys, ThermalStandard))
    end

    # The first unit on the variable axis has no time-series offer and so no link row.
    @testset "Time-series offer on a unit that is not first on the axis" begin
        sys = load_and_fix_system(PSITestSystems, "c_sys5_ed")
        unit = get_component(ThermalStandard, sys, "Alta")
        add_mbc!(sys, make_selector(ThermalStandard, "Alta"))
        set_operation_cost!(
            unit,
            to_market_bid_ts_cost(sys, unit, get_operation_cost(unit)),
        )
        @test isempty(update_vs_fresh_build(_mbc_model, sys, ThermalStandard))
    end

    @testset "Time-series startup and shutdown" begin
        sys = load_and_fix_system(PSITestSystems, "c_fixed_market_bid_cost")
        tweak_for_startup_shutdown!(sys)
        add_startup_shutdown_ts_a!(sys, true)
        @test isempty(update_vs_fresh_build(_mbc_model, sys, ThermalStandard))
    end

    @testset "Must-run unit with time-series startup and shutdown" begin
        sys = load_and_fix_system(PSITestSystems, "c_fixed_market_bid_cost")
        tweak_for_startup_shutdown!(sys)
        add_startup_shutdown_ts_a!(sys, true)
        PSY.set_commitment_mode!(
            get_component(ThermalStandard, sys, "Test Unit1"), PSY.CommitmentModes.MUST_RUN,
        )
        @test isempty(update_vs_fresh_build(_mbc_model, sys, ThermalStandard))
    end

    @testset "Time-series startup, multi-start" begin
        sys = create_multistart_sys(true, (4:16...,))
        mismatches = update_vs_fresh_build(
            (s; initial_time) -> _mbc_model(s; initial_time, multistart = true),
            sys, ThermalMultiStart)
        @test isempty(mismatches)
    end

    @testset "Offer slopes, breakpoints and cost at min that vary" begin
        @test isempty(
            update_vs_fresh_build(
                _mbc_model, build_sys_incr(true, true, true), ThermalStandard),
        )
        @test isempty(
            update_vs_fresh_build(
                _mbc_model, build_sys_decr2(true, true, true), InterruptiblePowerLoad),
        )
    end

    # A must-run unit is not in the `OnVariable` axis, so the right-hand side of its link
    # row holds the offset. Without `do_override_min_x` the first breakpoint moves.
    @testset "Must-run unit with a first breakpoint that moves" begin
        sys = build_sys_incr(false, true, false; do_override_min_x = false)
        PSY.set_commitment_mode!(
            get_component(SEL_INCR, sys), PSY.CommitmentModes.MUST_RUN)
        @test isempty(update_vs_fresh_build(_mbc_model, sys, ThermalStandard))
    end

    @testset "Time-series reserve demand curves" begin
        sys = PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true)
        static_ordc = first(get_components(PSY.has_demand_curve, PSY.OnlineReserve, sys))
        _add_ts_ordc!(sys, "ORDC_TS1", static_ordc;
            incrs_x = (0.03, 0.13, 0.07), incrs_y = (0.03, 0.13, 0.07))
        _add_ts_ordc!(sys, "NSPIN_TS", static_ordc; reserve_type = OfflineReserve,
            incrs_x = (0.03, 0.13, 0.07), incrs_y = (0.02, 0.14, 0.08))
        reserve_model(s; initial_time) = DecisionModel(
            _ordc_template(), s; name = "UC", store_variable_names = true,
            optimizer = HiGHS_optimizer, initial_time = initial_time)
        @test isempty(
            update_vs_fresh_build(
                reserve_model, sys, OnlineReserve{ReserveUp}, OfflineReserve),
        )
    end

    @testset "Time-series fuel cost with a no-load term" begin
        sys, _, _, _ = fuel_cost_time_series_system()
        @test isempty(update_vs_fresh_build(_uc_model, sys, ThermalStandard))
    end

    @testset "Plain time-series CostCurve on thermal dispatch" begin
        sys = load_and_fix_system(PSITestSystems, "c_sys5_ed")
        _set_plain_ts_cost_curve!(sys, get_component(ThermalStandard, sys, "Park City"))
        @test isempty(update_vs_fresh_build(_plain_dispatch_model, sys, ThermalStandard))

        # `_cost_mismatches` skips a missing container, so check that the build adds them.
        model = _plain_dispatch_model(
            sys;
            initial_time = first(PSY.get_forecast_initial_times(sys)),
        )
        @test build!(model; output_dir = mktempdir(), console_level = Logging.Error) ==
              PSI.ModelBuildStatus.BUILT
        container = PSI.get_optimization_container(model)
        for C in (
            PiecewiseLinearBlockCostCurveConstraint,
            PiecewiseLinearBlockCostCurve,
        )
            @test PSI.has_container_key(container, C, ThermalStandard)
        end
        @test !PSI.has_container_key(
            container, PiecewiseLinearBlockIncrementalOfferConstraint, ThermalStandard)
    end

    @testset "Per-device reserve offers that vary by window" begin
        sys = PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true)
        reserve = get_component(OnlineReserve{ReserveUp}, sys, "Reserve1")
        @test !isempty(_add_window_reserve_offers!(sys, reserve))
        offer_model(s; initial_time) = DecisionModel(
            _reserve_offer_template(), s; name = "UC", store_variable_names = true,
            optimizer = HiGHS_optimizer, initial_time = initial_time)
        @test isempty(update_vs_fresh_build(offer_model, sys, ThermalStandard))

        # A model that rebuilds reads the updated values, and the store writes them.
        initial_time = first(PSY.get_forecast_initial_times(sys))
        rebuilt = DecisionModel(_reserve_offer_template(), sys; name = "UC",
            optimizer = HiGHS_optimizer, initial_time = initial_time,
            rebuild_model = true)
        models = SimulationModels(; decision_models = [rebuilt])
        sequence = SimulationSequence(;
            models = models, ini_cond_chronology = InterProblemChronology())
        sim = Simulation(; name = "reserve_offer_rebuild", steps = 2, models = models,
            sequence = sequence, initial_time = initial_time,
            simulation_folder = mktempdir())
        @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
        @test execute!(sim; in_memory = false) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    end
end

# `first_value` in the first window and `later_value` in the later windows.
function _two_window_series(sys, name, first_value::T, later_value::T) where {T}
    resolution = first(PSY.get_time_series_resolutions(sys))
    horizon_count = IS.get_horizon_count(PSY.get_forecast_horizon(sys), resolution)
    data = OrderedDict{DateTime, Vector{T}}()
    for (w, initial_time) in enumerate(PSY.get_forecast_initial_times(sys))
        value = if w == 1
            first_value
        else
            later_value
        end
        data[initial_time] = fill(value, horizon_count)
    end
    return Deterministic(; name = name, data = data, resolution = resolution,
        interval = PSY.get_forecast_interval(sys))
end

_add_two_window_series!(sys, unit, first_curve, later_curve) = add_time_series!(
    sys, unit, _two_window_series(sys, "two_window_offer", first_curve, later_curve))

function _two_window_offer_system(first_curve, later_curve)
    sys = PSB.build_system(PSITestSystems, "c_sys5_uc")
    unit = get_component(ThermalStandard, sys, "Park City")
    add_mbc!(sys, make_selector(ThermalStandard, "Park City"))
    key = _add_two_window_series!(sys, unit, first_curve, later_curve)
    set_operation_cost!(
        unit,
        to_market_bid_ts_cost(sys, unit, get_operation_cost(unit);
            new_incremental_offer_curves = make_market_bid_ts_curve(
                key, nothing, IS.NaturalUnit())),
    )
    return sys
end

# The same two windows as a plain time series CostCurve of Park City.
function _two_window_plain_system(first_curve, later_curve)
    sys = PSB.build_system(PSITestSystems, "c_sys5_uc")
    unit = get_component(ThermalStandard, sys, "Park City")
    _set_plain_cost_curve!(
        unit,
        _add_two_window_series!(sys, unit, first_curve, later_curve),
    )
    return sys
end

function _no_min_model(sys; rebuild_model = false)
    template = POM.PowerOperationsProblemTemplate(
        NetworkModel(CopperPlateNetworkModel; use_slacks = true))
    set_device_model!(template, ThermalStandard, ThermalDispatchNoMin)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    model = DecisionModel(template, sys; optimizer = HiGHS_optimizer,
        horizon = Hour(24), interval = Hour(24), rebuild_model = rebuild_model)
    @test build!(model; output_dir = mktempdir(; cleanup = true)) ==
          PSI.ModelBuildStatus.BUILT
    IOM.advance_execution_count!(model)
    return model
end

@testset "In-place offer update checks each new window as the build does" begin
    convex_from_zero = PiecewiseStepData([0.0, 120.0, 170.0], [10.0, 20.0])
    from_30 = PiecewiseStepData([30.0, 120.0, 170.0], [10.0, 20.0])
    non_convex = PiecewiseStepData([0.0, 120.0, 170.0], [20.0, 10.0])
    model = _no_min_model(_two_window_offer_system(convex_from_zero, from_30))
    @test_throws "starts at 0.3. It must start at 0.0 (system base per unit, time step 1)." PSI.update_parameters!(
        model, PSI.SimulationState())
    model = _no_min_model(_two_window_offer_system(convex_from_zero, non_convex))
    @test_throws "is non-convex at time step 1" PSI.update_parameters!(
        model, PSI.SimulationState())
end

@testset "In-place plain CostCurve update checks the curvature of each new window" begin
    convex_from_zero = PiecewiseStepData([0.0, 120.0, 170.0], [10.0, 20.0])
    non_convex = PiecewiseStepData([0.0, 120.0, 170.0], [20.0, 10.0])
    model = _no_min_model(_two_window_plain_system(convex_from_zero, non_convex))
    @test_throws "Plain cost curve for ThermalStandard Park City is non-convex at time step 1" PSI.update_parameters!(
        model, PSI.SimulationState())
end

@testset "Offer update of a model that rebuilds checks the curvature of each new window" begin
    convex_from_zero = PiecewiseStepData([0.0, 120.0, 170.0], [10.0, 20.0])
    non_convex = PiecewiseStepData([0.0, 120.0, 170.0], [20.0, 10.0])
    for make_system in (_two_window_offer_system, _two_window_plain_system)
        model = _no_min_model(
            make_system(convex_from_zero, non_convex); rebuild_model = true)
        @test_throws "Park City is non-convex at time step 1" PSI.update_parameters!(
            model, PSI.SimulationState())
    end
end

# A second series of the same name, with a window every 12 hours.
function _add_12_hour_series!(sys, unit, name, value)
    start = first(PSY.get_forecast_initial_times(sys))
    resolution = first(PSY.get_time_series_resolutions(sys))
    horizon_count = IS.get_horizon_count(PSY.get_forecast_horizon(sys), resolution)
    data = OrderedDict(
        t => fill(value, horizon_count) for
        t in (start, start + Hour(12), start + Hour(24)))
    return add_time_series!(
        sys,
        unit,
        Deterministic(; name = name, data = data,
            resolution = resolution, interval = Hour(12)),
    )
end

@testset "Offer update reads the series at the model's interval" begin
    first_curve = PiecewiseStepData([0.0, 120.0, 170.0], [10.0, 20.0])
    later_curve = PiecewiseStepData([0.0, 120.0, 170.0], [15.0, 30.0])
    other_curve = PiecewiseStepData([0.0, 120.0, 170.0], [40.0, 50.0])
    sys = _two_window_offer_system(first_curve, later_curve)
    unit = get_component(ThermalStandard, sys, "Park City")
    _add_12_hour_series!(sys, unit, "two_window_offer", other_curve)
    model = _no_min_model(sys)
    PSI.update_parameters!(model, PSI.SimulationState())
    slopes = PSI.get_parameter_array(
        PSI.get_optimization_container(model),
        POM.IncrementalPiecewiseLinearSlopeParameter, ThermalStandard)
    @test slopes["Park City", :, 1].data == [15.0, 30.0]
end

@testset "Fuel cost update reads the series at the model's interval" begin
    sys = PSB.build_system(PSITestSystems, "c_sys5_uc")
    unit = get_component(ThermalStandard, sys, "Park City")
    key = add_time_series!(sys, unit, _two_window_series(sys, "fuel_cost", 3.0, 5.0))
    _add_12_hour_series!(sys, unit, "fuel_cost", 9.0)
    cost = deepcopy(get_operation_cost(unit))
    PSY.set_variable_operation_cost!(
        cost,
        PSY.EnergyInputCurve(LinearCurve(0.0, 5.0), PSY.MMBtu, key, u"USD" / PSY.MMBtu,
            PSY.EnergyInputType.FUEL),
    )
    set_operation_cost!(unit, cost)
    model = _no_min_model(sys)
    fuel_cost = PSI.get_parameter_array(
        PSI.get_optimization_container(model), FuelCostParameter, ThermalStandard)
    @test fuel_cost["Park City", :].data == fill(3.0, 24)
    PSI.update_parameters!(model, PSI.SimulationState())
    @test fuel_cost["Park City", :].data == fill(5.0, 24)
end

# A built model whose demand curve reserve moves to `later_curve` in the second window.
function _two_window_ordc_model(later_curve)
    sys = PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true)
    static_ordc = first(get_components(PSY.has_demand_curve, PSY.OnlineReserve, sys))
    ordc = OnlineReserve{ReserveUp}(;
        name = "ORDC_TS", available = true, time_frame = PSY.get_time_frame(static_ordc))
    add_service!(sys, ordc, get_components(ThermalStandard, sys))
    first_curve = PiecewiseStepData([0.0, 20.0, 40.0], [150.0, 27.5])
    key = add_time_series!(
        sys, ordc, _two_window_series(sys, "variable_cost", first_curve, later_curve))
    PSY.set_variable!(ordc, PSY.make_market_bid_ts_curve(key, nothing, IS.NaturalUnit()))
    model = DecisionModel(_ordc_template(), sys; optimizer = HiGHS_optimizer,
        horizon = Hour(24), interval = Hour(24))
    @test build!(model; output_dir = mktempdir(; cleanup = true)) ==
          PSI.ModelBuildStatus.BUILT
    IOM.advance_execution_count!(model)
    return model
end

@testset "Demand curve update checks each new window as the build does" begin
    from_10 = PiecewiseStepData([10.0, 20.0, 40.0], [150.0, 27.5])
    @test_throws "starts at 0.1. It must start at 0.0 (system base per unit, time step 1)." PSI.update_parameters!(
        _two_window_ordc_model(from_10), PSI.SimulationState())
    non_concave = PiecewiseStepData([0.0, 20.0, 40.0], [27.5, 150.0])
    @test_throws "OnlineReserve ORDC_TS is non-concave at time step 1" PSI.update_parameters!(
        _two_window_ordc_model(non_concave), PSI.SimulationState())
end

@testset "In-place reserve offer update checks the curvature of each new window" begin
    sys = PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true)
    reserve = get_component(OnlineReserve{ReserveUp}, sys, "Reserve1")
    _add_window_reserve_offers!(sys, reserve;
        later = p -> PiecewiseStepData([0.0, 50.0, 100.0], [2p, p]))
    model = DecisionModel(_reserve_offer_template(), sys; optimizer = HiGHS_optimizer,
        horizon = Hour(24), interval = Hour(24))
    @test build!(model; output_dir = mktempdir(; cleanup = true)) ==
          PSI.ModelBuildStatus.BUILT
    IOM.advance_execution_count!(model)
    @test_throws "for Reserve1 is non-convex at time step 1" PSI.update_parameters!(
        model, PSI.SimulationState())
end

@testset "Repeated in-place reserve offer updates keep only the current slope" begin
    sys = PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true)
    reserve = get_component(OnlineReserve{ReserveUp}, sys, "Reserve1")
    # Slopes 10 and 15 in the first window, then 20, 30 and 40.
    units = _add_window_reserve_offers!(sys, reserve;
        later = _ -> PiecewiseStepData([0.0, 30.0, 60.0, 100.0], [20.0, 30.0, 40.0]))
    name = get_name(first(units))
    model = DecisionModel(_reserve_offer_template(), sys; optimizer = HiGHS_optimizer,
        horizon = Hour(24), interval = Hour(24))
    @test build!(model; output_dir = mktempdir(; cleanup = true)) ==
          PSI.ModelBuildStatus.BUILT
    container = PSI.get_optimization_container(model)
    blocks =
        PSI.get_variable(container, POM.PiecewiseLinearBlockReserveOffer, ThermalStandard)
    objective_slopes() = [
        JuMP.coefficient(
            JuMP.objective_function(PSI.get_jump_model(model)),
            blocks["Reserve1", name, k, 1],
        ) / get_base_power(sys) for k in 1:3
    ]
    @test objective_slopes() ≈ [10.0, 15.0, 0.0]
    IOM.advance_execution_count!(model)
    for _ in 1:2
        PSI.update_parameters!(model, PSI.SimulationState())
        @test objective_slopes() ≈ [20.0, 30.0, 40.0]
    end
end
