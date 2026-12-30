# An in-place cost update must leave the model as a fresh build at the same time would:
# same objective coefficients, same cost expressions and same block-offer link rows.

const _COST_EXPRESSIONS = (
    ProductionCostExpression,
    FuelCostExpression,
    StartUpCostExpression,
    ShutDownCostExpression,
    FixedCostExpression,
    VOMCostExpression,
    FuelConsumptionExpression,
)

# The link rows hold the offset of the first breakpoint.
const _PWL_LINK_ROWS = (
    PiecewiseLinearBlockIncrementalOfferConstraint,
    PiecewiseLinearBlockDecrementalOfferConstraint,
    PiecewiseLinearBlockCostCurveConstraint,
)

# The sparse rows. The width rows hold the block widths, keyed (name, block, time step). The
# reserve offer rows are keyed (service, name, time step), and the width rows add the block.
const _PWL_SPARSE_ROWS = (
    PiecewiseLinearBlockIncrementalWidthConstraint,
    PiecewiseLinearBlockDecrementalWidthConstraint,
    PiecewiseLinearBlockCostCurveWidthConstraint,
    ReserveOfferBlockWidthConstraint,
    ReserveOfferLinkingConstraint,
)

function _named_terms(expr::JuMP.GenericQuadExpr)
    terms = _named_terms(expr.aff)
    for (c, a, b) in JuMP.quad_terms(expr)
        if !iszero(c)
            terms[join(sort!([JuMP.name(a), JuMP.name(b)]), " * ")] = c
        end
    end
    return terms
end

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

# The assigned entries of a dense container, keyed (name, time step). Only a device with an
# offer curve has a link row.
function _dense_entries(container, K, ::Type{T}) where {T}
    PSI.has_container_key(container, K, T) || return Dict()
    array = _dense_array(container, K, T)
    return Dict(
        (name, t) => array[name, t] for
        name in axes(array, 1), t in axes(array, 2) if isassigned(array, name, t))
end

_dense_array(container, E::Type{<:IOM.ExpressionType}, T) =
    PSI.get_expression(container, E, T)
_dense_array(container, C::Type{<:IOM.ConstraintType}, T) =
    PSI.get_constraint(container, C, T)

function _sparse_entries(container, C, ::Type{T}) where {T}
    PSI.has_container_key(container, C, T) || return Dict()
    return PSI.get_constraint(container, C, T).data
end

# Compare the entries of two containers. An entry that only one model has is a mismatch.
function _entry_mismatches(updated, fresh, terms, label)
    out = String[]
    for k in union(keys(updated), keys(fresh))
        if !haskey(updated, k)
            push!(out, "$(label)[$(k)]: missing in the updated model")
        elseif !haskey(fresh, k)
            push!(out, "$(label)[$(k)]: only in the updated model")
        else
            append!(
                out,
                _term_mismatches(terms(updated[k]), terms(fresh[k]), "$(label)[$(k)]"),
            )
        end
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
        append!(
            out,
            _entry_mismatches(
                _dense_entries(c_up, E, T), _dense_entries(c_fr, E, T), _named_terms, E),
        )
    end
    for C in _PWL_SPARSE_ROWS
        append!(
            out,
            _entry_mismatches(
                _sparse_entries(c_up, C, T), _sparse_entries(c_fr, C, T), _row_terms, C),
        )
    end
    for C in _PWL_LINK_ROWS
        append!(
            out,
            _entry_mismatches(
                _dense_entries(c_up, C, T), _dense_entries(c_fr, C, T), _row_terms, C),
        )
    end
    return out
end

function _built(make_model, sys, initial_time)
    model = make_model(sys; initial_time = initial_time)
    @test build!(model; output_dir = mktempdir(), console_level = Logging.Error) ==
          PSI.ModelBuildStatus.BUILT
    return model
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

    fresh = _built(make_model, sys, initial_times[2])
    return reduce(vcat, [_cost_mismatches(updated, fresh, T) for T in types])
end

"""
Update one model in place to the windows A, B, A, B. Return the cost mismatches of each state
against a fresh build of that window, and the differences between the two fresh builds.
"""
function repeated_update_vs_fresh_build(make_model, sys, types::Type...)
    initial_times = collect(PSY.get_forecast_initial_times(sys))[1:2]
    model = _built(make_model, sys, first(initial_times))
    fresh = [_built(make_model, sys, t) for t in initial_times]
    out = String[]
    for (step, w) in enumerate((1, 2, 1, 2))
        IOM.set_execution_count!(model, w - 1)
        PSI.update_parameters!(model, PSI.SimulationState())
        for T in types
            append!(out, "update $(step): " .* _cost_mismatches(model, fresh[w], T))
        end
    end
    between = reduce(vcat, [_cost_mismatches(fresh[1], fresh[2], T) for T in types])
    return out, between
end

function _mbc_model(sys; initial_time, multistart = false)
    template = PSI.get_template(build_generic_mbc_model(sys; multistart = multistart))
    return DecisionModel(template, sys; name = "UC", store_variable_names = true,
        optimizer = HiGHS_optimizer_small_gap, initial_time = initial_time)
end

_uc_model(sys; initial_time) = DecisionModel(
    test_template_unit_commitment(CopperPlateNetwork), sys; name = "UC",
    store_variable_names = true, optimizer = HiGHS_optimizer_small_gap,
    initial_time = initial_time)

_reserve_offer_model(sys; initial_time) = DecisionModel(
    _reserve_offer_template(), sys; name = "UC", store_variable_names = true,
    optimizer = HiGHS_optimizer, initial_time = initial_time)

# A logical unit and its helpers, from the tests of PowerOperationsModels.
include(joinpath(pkgdir(POM), "test", "test_utils", "logical_unit_systems.jl"))
# The system with a ShiftablePowerLoad.
include(joinpath(pkgdir(POM), "test", "test_utils", "add_components_to_system.jl"))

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

# `add_startup_shutdown_ts_a!` changes only the constant term of the shut-down series. The
# shut-down cost reads the proportional term.
function _set_two_window_shutdown!(sys; later = 1.5)
    unit = get_component(ThermalStandard, sys, "Test Unit1")
    key = add_time_series!(
        sys,
        unit,
        _two_window_series(
            sys, "two_window_shut_down", LinearFunctionData(0.5),
            LinearFunctionData(later)),
    )
    cost = deepcopy(get_operation_cost(unit))
    PSY.set_shut_down!(cost, TimeSeriesLinearCurve(key))
    set_operation_cost!(unit, cost)
    return
end

function _set_variable_cost!(unit, curve)
    cost = deepcopy(get_operation_cost(unit))
    PSY.set_variable_operation_cost!(cost, curve)
    set_operation_cost!(unit, cost)
    return
end

# The unit with the price series gets a VOM cost. A second unit gets `static_curve`, a static
# quadratic curve.
function _fuel_vom_quadratic_system(
    static_curve = CostCurve(
        QuadraticCurve(0.01, 5.0, 0.0), IS.NaturalUnit(), LinearCurve(2.0)),
)
    sys, series_unit, _, _ = fuel_cost_time_series_system()
    series_cost = PSY.get_variable_operation_cost(get_operation_cost(series_unit))
    _set_variable_cost!(
        series_unit,
        PSY.EnergyInputCurve(; value_curve = LinearCurve(0.0, 5.0),
            energy_input_units = PSY.MMBtu,
            energy_input_cost_time_series = PSY.get_energy_input_cost_time_series(
                series_cost),
            energy_input_cost_units = u"USD" / PSY.MMBtu, vom_cost = LinearCurve(2.0)),
    )
    static_unit = first(
        g for g in get_components(ThermalStandard, sys) if
        get_name(g) != get_name(series_unit))
    _set_variable_cost!(static_unit, static_curve)
    return sys
end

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

# A plain time series curve from zero or the minimum, with a series for the cost at its start.
function _set_committed_ts_curve!(sys, unit, slopes)
    limits = _power_range(unit)
    span = limits.max - limits.min
    ts = make_deterministic_ts(
        sys, "plain_cost_curve",
        PiecewiseStepData([limits.min, limits.min + 0.3 * span, limits.max], slopes),
        (0.0, 0.001 * span, 0.01 * span), (0.0, 0.1, 1.0);
        override_min_x = limits.min, override_max_x = limits.max)
    key = add_time_series!(sys, unit, ts)
    at_min = add_time_series!(
        sys, unit, make_deterministic_ts(sys, "plain_at_min", 100.0, 1.5, 40.0))
    _set_variable_cost!(unit, make_market_bid_ts_curve(key, at_min, IS.NaturalUnit()))
    return
end
_power_range(unit) = PSY.get_active_power_limits(unit, u"NU")
# A shift can put the served load above the demand.
_power_range(load::PSY.ControllableLoad) =
    (min = 0.0, max = 2.0 * PSY.get_max_active_power(load, u"NU"))

# The time series parameters are fixed variables, as in a simulation.
function _recurrent_model(device_models...)
    return function (sys; initial_time)
        template = POM.PowerOperationsProblemTemplate(
            NetworkModel(CopperPlateNetwork; use_slacks = true))
        set_device_model!(template, PowerLoad, StaticPowerLoad)
        for (D, F) in device_models
            set_device_model!(template, D, F)
        end
        model = DecisionModel(template, sys; name = "M", store_variable_names = true,
            optimizer = HiGHS_optimizer, initial_time = initial_time,
            initialize_model = false)
        PSI.get_optimization_container(model).built_for_recurrent_solves = true
        return model
    end
end

function _plain_dispatch_model(sys; initial_time)
    template = POM.PowerOperationsProblemTemplate(
        NetworkModel(CopperPlateNetwork; use_slacks = true))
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
        NetworkModel(CopperPlateNetwork; use_slacks = true))
    set_device_model!(template, ThermalStandard, ThermalBasicUnitCommitment)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    set_service_model!(template, ServiceModel(OnlineReserve{ReserveUp}, RangeReserve))
    return template
end

_add_two_window_series!(sys, unit, first_curve, later_curve) = add_time_series!(
    sys, unit, _two_window_series(sys, "two_window_offer", first_curve, later_curve))

function _set_two_window_offer!(sys, unit, first_curve, later_curve)
    add_mbc!(sys, make_selector(typeof(unit), get_name(unit)))
    key = _add_two_window_series!(sys, unit, first_curve, later_curve)
    set_operation_cost!(
        unit,
        to_market_bid_ts_cost(sys, unit, get_operation_cost(unit);
            new_incremental_offer_curves = make_market_bid_ts_curve(
                key, nothing, IS.NaturalUnit())),
    )
    return
end

function _two_window_offer_system(first_curve, later_curve)
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"))
    _set_two_window_offer!(
        sys, get_component(ThermalStandard, sys, "Park City"), first_curve, later_curve)
    return sys
end

# The storage sells and buys with offers that have new prices and new widths in the second
# window.
function _two_window_storage_system()
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_bat"))
    unit = only(get_components(EnergyReservoirStorage, sys))
    add_mbc!(
        sys, make_selector(EnergyReservoirStorage, get_name(unit)); decremental = true)
    sides = (
        ("offer", PiecewiseStepData([0.0, 20.0, 50.0], [30.0, 40.0]),
            PiecewiseStepData([0.0, 30.0, 50.0], [35.0, 50.0])),
        ("bid", PiecewiseStepData([0.0, 20.0, 50.0], [25.0, 15.0]),
            PiecewiseStepData([0.0, 30.0, 50.0], [20.0, 10.0])),
    )
    curves = map(sides) do (name, first_curve, later_curve)
        key = add_time_series!(
            sys, unit, _two_window_series(sys, name, first_curve, later_curve))
        return make_market_bid_ts_curve(key, nothing, IS.NaturalUnit())
    end
    set_operation_cost!(
        unit,
        to_market_bid_ts_cost(sys, unit, get_operation_cost(unit);
            new_incremental_offer_curves = curves[1],
            new_decremental_offer_curves = curves[2]),
    )
    return sys
end

function _storage_model(sys; initial_time)
    template = POM.PowerOperationsProblemTemplate(
        NetworkModel(CopperPlateNetwork; use_slacks = true))
    set_device_model!(template, ThermalStandard, ThermalBasicDispatch)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    set_device_model!(template, EnergyReservoirStorage, StorageDispatchWithReserves)
    return DecisionModel(template, sys; name = "UC", store_variable_names = true,
        optimizer = HiGHS_optimizer, initial_time = initial_time)
end

function _logical_model(sys; initial_time)
    template = POM.PowerOperationsProblemTemplate(
        NetworkModel(CopperPlateNetwork; use_slacks = true))
    set_device_model!(template, ThermalStandard, ThermalBasicDispatch)
    set_device_model!(template, PSY.LogicalGenerationUnit, LogicalUnitBasicDispatch)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    return DecisionModel(template, sys; name = "ED", store_variable_names = true,
        optimizer = HiGHS_optimizer, initial_time = initial_time)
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
        _set_two_window_shutdown!(sys)
        @test isempty(update_vs_fresh_build(_mbc_model, sys, ThermalStandard))
    end

    @testset "Must-run unit with time-series startup and shutdown" begin
        sys = load_and_fix_system(PSITestSystems, "c_fixed_market_bid_cost")
        tweak_for_startup_shutdown!(sys)
        add_startup_shutdown_ts_a!(sys, true)
        _set_two_window_shutdown!(sys)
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

    @testset "A cost that is zero in one window" begin
        sys = load_sys_incr()
        add_startup_shutdown_ts_a!(sys, true)
        _set_two_window_shutdown!(sys; later = 0.0)
        mismatches, between =
            repeated_update_vs_fresh_build(_mbc_model, sys, ThermalStandard)
        @test isempty(mismatches)
        @test any(startswith("ShutDownCostExpression"), between)
    end

    @testset "Time-series reserve demand curves" begin
        sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true))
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

        # `_cost_mismatches` skips a container only if both models lack it, so check that
        # the build adds them.
        model = _built(
            _plain_dispatch_model, sys, first(PSY.get_forecast_initial_times(sys)))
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

    @testset "Plain time-series CostCurve with an OnVariable" begin
        for (system, T, F, name, slopes) in (
            ("c_sys5_uc", ThermalStandard, ThermalBasicUnitCommitment, "Park City",
                [20.0, 30.0]),
            ("c_sys5_uc", ThermalStandard, ThermalCompactUnitCommitment, "Park City",
                [20.0, 30.0]),
            ("c_sys5_il", InterruptiblePowerLoad, PowerLoadInterruption, "IloadBus4",
                [150.0, 5.0]),
        )
            sys = deepcopy(PSB.build_system(PSITestSystems, system))
            _set_committed_ts_curve!(sys, get_component(T, sys, name), slopes)
            make_model =
                _recurrent_model((ThermalStandard, ThermalBasicUnitCommitment), (T, F))
            mismatches, between = repeated_update_vs_fresh_build(make_model, sys, T)
            @test isempty(mismatches)
            @test any(contains("OnVariable"), between)
        end
    end

    @testset "Time-series cost of the served load of PowerLoadShift" begin
        sys, load = _build_shiftable_load_system()
        _set_committed_ts_curve!(sys, load, [150.0, 120.0])
        make_model = _recurrent_model(
            (ThermalStandard, ThermalBasicDispatch),
            (ShiftablePowerLoad, PowerLoadShift))
        mismatches, between =
            repeated_update_vs_fresh_build(make_model, sys, ShiftablePowerLoad)
        @test isempty(mismatches)
        @test any(startswith("objective"), between)
    end

    @testset "Curtailment cost $(typeof(curve).name.name) follows the forecast" for curve in
                                                                                    (
        PSY.QuadraticCurve(0.1, -40.0, 0.0),
        PSY.PiecewisePointCurve([(0.0, 0.0), (50.0, -1000.0), (1000.0, 40000.0)]),
    )
        sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_re"))
        for unit in get_components(RenewableDispatch, sys)
            set_operation_cost!(
                unit,
                PSY.RenewableGenerationCost(;
                    variable_operation_cost = zero(CostCurve),
                    curtailment_cost = CostCurve(curve, IS.NaturalUnit())),
            )
        end
        make_model = _recurrent_model(
            (ThermalStandard, ThermalBasicDispatch),
            (RenewableDispatch, RenewableFullDispatch))
        initial_times = collect(PSY.get_forecast_initial_times(sys))[1:2]
        updated = _built(make_model, sys, first(initial_times))
        IOM.set_execution_count!(updated, 1)
        PSI.update_parameters!(updated, PSI.SimulationState())
        objectives = map((updated, _built(make_model, sys, last(initial_times)))) do model
            jump_model = PSI.get_jump_model(model)
            JuMP.optimize!(jump_model)
            return JuMP.objective_value(jump_model)
        end
        @test objectives[1] ≈ objectives[2] rtol = 1e-6
    end

    @testset "Repeated updates to the windows A, B, A, B" begin
        function check(make_model, sys, T)
            mismatches, between = repeated_update_vs_fresh_build(make_model, sys, T)
            @test isempty(mismatches)
            # Flat data would pass the check above.
            @test !isempty(between)
            return between
        end
        offers = build_sys_incr(true, true, true; create_extra_tranches = true)
        check(_mbc_model, offers, ThermalStandard)
        check(_mbc_model, build_sys_decr2(true, true, true), InterruptiblePowerLoad)

        startup = load_sys_incr()
        add_startup_shutdown_ts_a!(startup, true)
        _set_two_window_shutdown!(startup)
        between = check(_mbc_model, startup, ThermalStandard)
        @test any(startswith("ShutDownCostExpression"), between)

        fuel = _fuel_vom_quadratic_system()
        model = _built(_uc_model, fuel, first(PSY.get_forecast_initial_times(fuel)))
        vom = PSI.get_expression(
            PSI.get_optimization_container(model), VOMCostExpression, ThermalStandard)
        @test any(!isempty(_named_terms(e)) for e in vom)
        objective = JuMP.objective_function(PSI.get_jump_model(model))
        @test !isempty(collect(JuMP.quad_terms(objective)))
        check(_uc_model, fuel, ThermalStandard)

        quadratic_fuel = _fuel_vom_quadratic_system(
            PSY.EnergyInputCurve(
                QuadraticCurve(0.01, 5.0, 0.0), PSY.MMBtu, 2.0, u"USD" / PSY.MMBtu,
                PSY.EnergyInputType.FUEL),
        )
        check(_uc_model, quadratic_fuel, ThermalStandard)

        # The offers have 2 blocks in the first window and 3 in the second.
        reserves =
            deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true))
        reserve = get_component(OnlineReserve{ReserveUp}, reserves, "Reserve1")
        _add_window_reserve_offers!(reserves, reserve)
        check(_reserve_offer_model, reserves, ThermalStandard)

        must_run = build_sys_incr(true, true, true)
        PSY.set_commitment_mode!(
            get_component(SEL_INCR, must_run), PSY.CommitmentModes.MUST_RUN)
        check(_mbc_model, must_run, ThermalStandard)
    end

    @testset "Time-series offers on the two sides of a storage" begin
        sys = _two_window_storage_system()
        mismatches, between = repeated_update_vs_fresh_build(
            _storage_model, sys, EnergyReservoirStorage)
        @test isempty(mismatches)
        @test any(startswith("objective"), between)
    end

    @testset "Time-series offer on a logical unit" begin
        sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"))
        replace_thermals_with_logical_units!(sys; names = ("Park City",))
        _set_two_window_offer!(
            sys, get_component(PSY.LogicalGenerationUnit, sys, "Park City"),
            PiecewiseStepData([0.0, 120.0, 170.0], [10.0, 20.0]),
            PiecewiseStepData([0.0, 80.0, 170.0], [15.0, 30.0]))
        mismatches, between = repeated_update_vs_fresh_build(
            _logical_model, sys, PSY.LogicalGenerationUnit)
        @test isempty(mismatches)
        @test !isempty(between)
    end

    # The comparison must see each of these differences between two equal models.
    @testset "The comparison reports differences" begin
        x = JuMP.@variable(JuMP.Model(), base_name = "x")
        @test length(
            _term_mismatches(
                _named_terms(1.0 * x * x), _named_terms(2.0 * x * x), "quad"),
        ) == 1

        sys = build_sys_incr(true, true, true)
        t0 = first(PSY.get_forecast_initial_times(sys))
        updated, fresh = _built(_mbc_model, sys, t0), _built(_mbc_model, sys, t0)
        mismatches() = _cost_mismatches(updated, fresh, ThermalStandard)
        @test isempty(mismatches())

        container = PSI.get_optimization_container(updated)
        vom = PSI.get_expression(container, VOMCostExpression, ThermalStandard)
        entry = vom[first(axes(vom, 1)), 1]
        JuMP.add_to_expression!(entry, 1.0)
        @test occursin("VOMCostExpression", only(mismatches()))
        JuMP.add_to_expression!(entry, -1.0)

        widths = PSI.get_constraint(
            container, PiecewiseLinearBlockIncrementalWidthConstraint, ThermalStandard)
        jump_model = PSI.get_jump_model(updated)
        extra = JuMP.@variable(jump_model, base_name = "extra_block", lower_bound = 0.0)
        widths[("extra", 9, 1)] = JuMP.@constraint(jump_model, extra <= 0.0)
        @test occursin("only in the updated model", only(mismatches()))
    end

    @testset "Per-device reserve offers that vary by window" begin
        sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true))
        reserve = get_component(OnlineReserve{ReserveUp}, sys, "Reserve1")
        @test !isempty(_add_window_reserve_offers!(sys, reserve))
        @test isempty(
            update_vs_fresh_build(_reserve_offer_model, sys, ThermalStandard))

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

# The same two windows as a plain time series CostCurve of Park City.
function _two_window_plain_system(first_curve, later_curve)
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"))
    unit = get_component(ThermalStandard, sys, "Park City")
    _set_plain_cost_curve!(
        unit,
        _add_two_window_series!(sys, unit, first_curve, later_curve),
    )
    return sys
end

function _no_min_model(sys; rebuild_model = false)
    template = POM.PowerOperationsProblemTemplate(
        NetworkModel(CopperPlateNetwork; use_slacks = true))
    set_device_model!(template, ThermalStandard, ThermalDispatchNoMin)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    model = DecisionModel(template, sys; optimizer = HiGHS_optimizer,
        horizon = Hour(24), interval = Hour(24), rebuild_model = rebuild_model)
    @test build!(model; output_dir = mktempdir(; cleanup = true)) ==
          PSI.ModelBuildStatus.BUILT
    IOM.advance_execution_count!(model)
    return model
end

@testset "The VOM cost of a time-series offer enters the model one time" begin
    sys = _two_window_offer_system(
        PiecewiseStepData([0.0, 120.0, 170.0], [10.0, 20.0]),
        PiecewiseStepData([0.0, 120.0, 170.0], [15.0, 30.0]))
    unit = get_component(ThermalStandard, sys, "Park City")
    cost = deepcopy(get_operation_cost(unit))
    offer = PSY.get_incremental_offer_curves(cost)
    PSY.set_incremental_offer_curves!(
        cost,
        CostCurve(PSY.get_value_curve(offer), PSY.get_power_units(offer), LinearCurve(7.0)),
    )
    set_operation_cost!(unit, cost)

    model = _no_min_model(sys)
    power = PSI.get_variable(
        PSI.get_optimization_container(model), ActivePowerVariable, ThermalStandard)
    vom_coefficient() = JuMP.coefficient(
        JuMP.objective_function(PSI.get_jump_model(model)), power["Park City", 1])
    # 7 USD/MWh on a system base of 100 MVA and steps of one hour.
    @test vom_coefficient() ≈ 700.0
    for _ in 1:2
        PSI.update_parameters!(model, PSI.SimulationState())
        @test vom_coefficient() ≈ 700.0
    end
end

@testset "A FixedOutput unit with a time-series offer has no offer parameter" begin
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_re"))
    wind = first(sort!(collect(get_components(RenewableDispatch, sys)); by = get_name))
    _set_two_window_offer!(
        sys, wind,
        PiecewiseStepData([0.0, 120.0, 170.0], [10.0, 20.0]),
        PiecewiseStepData([0.0, 120.0, 170.0], [15.0, 30.0]))
    template = POM.PowerOperationsProblemTemplate(
        NetworkModel(CopperPlateNetwork; use_slacks = true))
    set_device_model!(template, ThermalStandard, ThermalDispatchNoMin)
    set_device_model!(template, RenewableDispatch, FixedOutput)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    model = DecisionModel(template, sys; optimizer = HiGHS_optimizer,
        horizon = Hour(24), interval = Hour(24))
    @test build!(model; output_dir = mktempdir(; cleanup = true)) ==
          PSI.ModelBuildStatus.BUILT
    IOM.advance_execution_count!(model)
    PSI.update_parameters!(model, PSI.SimulationState())
    @test !PSI.has_container_key(
        PSI.get_optimization_container(model),
        POM.IncrementalPiecewiseLinearSlopeParameter, RenewableDispatch)
end

@testset "Reserve offers with no price in one window" begin
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true))
    reserve = get_component(OnlineReserve{ReserveUp}, sys, "Reserve1")
    _add_window_reserve_offers!(
        sys, reserve; later = _ -> PiecewiseStepData([0.0, 100.0], [0.0]))
    mismatches, between = repeated_update_vs_fresh_build(
        _reserve_offer_model, sys, ThermalStandard)
    @test isempty(mismatches)
    @test !isempty(between)
end

# A bid with no quantity, and a cost at minimum that changes with the window.
function _set_empty_bid!(sys, load)
    curve = PiecewiseStepData([0.0, 0.0], [0.0])
    key = add_time_series!(sys, load, _two_window_series(sys, "empty_bid", curve, curve))
    at_min =
        add_time_series!(sys, load, _two_window_series(sys, "empty_bid_at_min", 5.0, 7.0))
    set_operation_cost!(
        load,
        to_market_bid_ts_cost(sys, load, get_operation_cost(load);
            new_decremental_offer_curves = make_market_bid_ts_curve(
                key, at_min, IS.NaturalUnit())),
    )
    return
end

# One load with a bid that has a quantity, and one load with a bid that has none.
function _priced_and_empty_load_system()
    sys = build_sys_decr2(true, true, true)
    priced = get_component(SEL_DECR, sys)
    load = InterruptiblePowerLoad(;
        name = "no_quantity", available = true, bus = get_bus(priced),
        active_power = get_active_power(priced, u"CU"), reactive_power = 0.0,
        max_active_power = get_max_active_power(priced, u"CU"),
        max_reactive_power = 0.0,
        operation_cost = PSY.LoadCost(nothing), base_power = get_base_power(priced),
        conformity = PSY.get_conformity(priced), input_basis = u"CU")
    add_component!(sys, load)
    for metadata in IS.list_time_series_metadata(priced)
        IS.get_name(metadata) == "max_active_power" || continue
        add_time_series!(
            sys, load, get_time_series(priced, IS.get_time_series_key(metadata)))
    end
    add_mbc!(
        sys, make_selector(InterruptiblePowerLoad, "no_quantity");
        incremental = false, decremental = true)
    _set_empty_bid!(sys, load)
    return sys
end

function _empty_load_system()
    sys = load_sys_decr2()
    _set_empty_bid!(sys, only(get_components(InterruptiblePowerLoad, sys)))
    return sys
end

_load_model(::Type{F}) where {F} =
    (sys; initial_time) -> begin
        template = POM.PowerOperationsProblemTemplate(
            NetworkModel(CopperPlateNetwork; use_slacks = true))
        set_device_model!(template, ThermalStandard, ThermalBasicUnitCommitment)
        set_device_model!(template, PowerLoad, StaticPowerLoad)
        set_device_model!(template, InterruptiblePowerLoad, F)
        return DecisionModel(template, sys; name = "UC", store_variable_names = true,
            optimizer = HiGHS_optimizer, initial_time = initial_time)
    end

@testset "A load with a bid of no quantity: $F" for F in (
    PowerLoadDispatch, PowerLoadInterruption)
    for make_system in (_priced_and_empty_load_system, _empty_load_system)
        mismatches, _ = repeated_update_vs_fresh_build(
            _load_model(F), make_system(), InterruptiblePowerLoad)
        @test isempty(mismatches)
    end
end

@testset "A cost update follows the rows of the build and not the availability" begin
    sys = _two_window_offer_system(
        PiecewiseStepData([0.0, 120.0, 170.0], [10.0, 20.0]),
        PiecewiseStepData([0.0, 120.0, 170.0], [15.0, 30.0]))
    model = _no_min_model(sys)
    set_available!(get_component(ThermalStandard, sys, "Park City"), false)
    PSI.update_parameters!(model, PSI.SimulationState())
    slopes = PSI.get_parameter_array(
        PSI.get_optimization_container(model),
        POM.IncrementalPiecewiseLinearSlopeParameter, ThermalStandard)
    @test slopes["Park City", :, 1].data == [15.0, 30.0]
end

@testset "A cost update names a component that left the system" begin
    sys = _two_window_offer_system(
        PiecewiseStepData([0.0, 120.0, 170.0], [10.0, 20.0]),
        PiecewiseStepData([0.0, 120.0, 170.0], [15.0, 30.0]))
    model = _no_min_model(sys)
    remove_component!(sys, get_component(ThermalStandard, sys, "Park City"))
    @test_throws "named 'Park City' is no longer in the system; cannot update parameter" PSI.update_parameters!(
        model, PSI.SimulationState())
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
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"))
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
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true))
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
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true))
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
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true))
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
