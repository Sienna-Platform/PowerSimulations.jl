# Simulations that derive forecast windows from SingleTimeSeries and do not change the System.
include(joinpath(BASE_DIR, "test/test_utils/ephemeral_simulation_utils.jl"))

# The load parameter of every execution, at every step, is the slice of the stored series.
function check_load_slices(out, key, sys, horizon_steps, interval_steps)
    loads = sort!(collect(PSY.get_available_components(PowerLoad, sys)); by = get_name)
    series = [
        IS.get_time_series_values(IS.SingleTimeSeries, load, "max_active_power") for
        load in loads
    ]
    values = abs.(out[key])
    block = horizon_steps * length(loads)
    executions = div(length(values), block)
    @test executions >= 3
    for k in 0:(executions - 1)
        # The read applies the series' units, so the values are already in MW.
        expected = [
            series[j][k * interval_steps + t] for t in 1:horizon_steps for
            j in eachindex(loads)
        ]
        @test isapprox(values[(k * block + 1):((k + 1) * block)], expected; rtol = 1e-6)
    end
    return
end

const LOAD_KEY = "ActivePowerTimeSeriesParameter PowerLoad"

function read_only_copy(sys)
    path = joinpath(mktempdir(; cleanup = true), "case.json")
    PSY.to_file(sys, path)
    return PSY.from_file(path; time_series_read_only = true)
end

@testset "UC and ED with different horizons and intervals" begin
    uc_sys = read_only_copy(static_psb_system(UC_SYSTEM_NAME))
    ed_sys = read_only_copy(static_psb_system(ED_SYSTEM_NAME))
    before = serialized_document.((uc_sys, ed_sys))
    out = two_stage_results(uc_sys, ed_sys, Hour(4), Hour(1))
    @test serialized_document.((uc_sys, ed_sys)) == before
    @test length(out["UC objective"]) == 3
    @test length(out["ED objective"]) == 72
    check_load_slices(out, "UC $LOAD_KEY", uc_sys, 48, 24)
    check_load_slices(out, "ED $LOAD_KEY", ed_sys, 4, 1)
end

# `late` and `early` store one array. `early` starts `lead` hours before the forecast grid.
@testset "One static array at two starts updates each load with its own values" begin
    lead = 50
    profile = [0.5 + 0.001 * t for t in 1:(72 + lead)]
    function profile_series(start)
        stamps = collect(range(start; step = Hour(1), length = length(profile)))
        return IS.SingleTimeSeries(
            "max_active_power",
            TimeArray(stamps, profile);
            PSB.component_base("active_power")...)
    end
    sys, load = one_load_base()
    PSY.add_time_series!(
        sys, load, forecast_from_static(hourly_load_series(72), 24, 24))
    t0 = DateTime("2024-01-01")
    for (name, start) in (("late", t0), ("early", t0 - Hour(lead)))
        other = PSY.PowerLoad(; name = name, available = true, bus = PSY.get_bus(load),
            active_power = 1.0, reactive_power = 0.0, base_power = 100.0,
            max_active_power = 1.0, max_reactive_power = 0.0, input_basis = u"CU")
        PSY.add_component!(sys, other)
        PSY.add_time_series!(sys, other, profile_series(start))
    end
    template = POM.PowerOperationsProblemTemplate(
        NetworkModel(CopperPlateNetwork; use_slacks = true))
    set_device_model!(template, ThermalStandard, ThermalBasicDispatch)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    model = named_decision_model(template, sys, "ED", Hour(24), Hour(24))
    models = SimulationModels(; decision_models = [model])
    sim = run_simulation_case(models, SimulationSequence(; models))
    out =
        read_case_results(sim, ("ED",), ((ActivePowerTimeSeriesParameter, PowerLoad),), ())
    # Rows are in (time, name) order: early, late, load1.
    expected = [
        100.0 * value for k in 0:2 for t in 1:24 for value in (
            profile[lead + 24k + t], profile[24k + t], 0.6 + 0.01 * (24k + t))
    ]
    @test isapprox(abs.(out["ED $LOAD_KEY"]), expected; rtol = 1e-6)
end

@testset "Time-varying fuel cost updates from a SingleTimeSeries" begin
    sys = fuel_cost_system()
    before = serialized_document(sys)
    out = single_stage_results(
        hydro_thermal_template(
            NetworkModel(CopperPlateNetwork; use_slacks = true), ThermalBasicDispatch),
        sys,
        (LOAD_PARAMETERS..., (FuelCostParameter, ThermalStandard)),
    )
    @test serialized_document(sys) == before
    @test out["ED FuelCostParameter ThermalStandard"] ≈ [1.0 + 0.1 * t for t in 1:72]
end

@testset "Branch rating series on a reduced network" begin
    sys = branch_rating_system()
    before = serialized_document(sys)
    out = single_stage_results(
        branch_rating_template(),
        sys,
        (LOAD_PARAMETERS..., (BranchRatingTimeSeriesParameter, Line)),
    )
    @test serialized_document(sys) == before
    line = first(sort!(collect(get_components(Line, sys)); by = get_name))
    series = [(0.5 + 0.002 * t) * PSY.get_rating(line, u"MVA") for t in 1:72]
    # The two parallel circuits are equal, so the arc rating is twice the member rating.
    @test out["ED BranchRatingTimeSeriesParameter Line"] ≈ 2.0 .* series
end

@testset "Mixed forecasts and static series simulate as an all-forecast System" begin
    mixed = mixed_data_results()
    reference = mixed_data_results(; reference = true)
    @test keys(mixed) == keys(reference)
    for key in sort!(collect(keys(mixed)))
        @test length(mixed[key]) == length(reference[key])
        @test maximum(abs, mixed[key] .- reference[key]) <= 1.0e-6
    end
end

@testset "An emulator updates the fuel cost, rebuild_model = $rebuild" for rebuild in
                                                                           (false, true)
    # The unit with the series is the cheapest on the first day and the dearest after it.
    prices = [fill(0.1, 24); fill(100.0, 144)]
    sys = fuel_cost_system(prices)
    # Without minimum limits and free hydro, the price order alone sets the dispatch.
    for unit in get_components(ThermalStandard, sys)
        max_power = PSY.get_active_power_limits(unit, u"MW").max
        PSY.set_active_power_limits!(unit, (min = 0.0u"MW", max = max_power * u"MW"))
    end
    function template()
        thermal_only = POM.PowerOperationsProblemTemplate(
            NetworkModel(CopperPlateNetwork; use_slacks = true))
        set_device_model!(thermal_only, ThermalStandard, ThermalBasicDispatch)
        set_device_model!(thermal_only, PowerLoad, StaticPowerLoad)
        return thermal_only
    end
    out = emulated_results(template, sys; rebuild_model = rebuild)
    price = read_realized_parameter(out, FuelCostParameter, ThermalStandard)
    @test sort(price, :DateTime).value == prices[1:48]
    unit = only(unique(price.name))
    power = read_realized_variable(out, ActivePowerVariable, ThermalStandard)
    dispatch = sort(filter(:name => ==(unit), power), :DateTime).value
    max_power =
        PSY.get_active_power_limits(
            PSY.get_component(ThermalStandard, sys, unit), u"MW").max
    @test dispatch ≈ [fill(max_power, 24); zeros(24)]
end

@testset "An emulator updates a time series offer" begin
    sys = static_psb_system(UC_SYSTEM_NAME)
    # Without minimum limits, the price order alone sets the dispatch. Sundance can serve
    # the full load.
    for thermal in get_components(ThermalStandard, sys)
        max_power = PSY.get_active_power_limits(thermal, u"MW").max
        PSY.set_active_power_limits!(thermal, (min = 0.0u"MW", max = max_power * u"MW"))
    end
    unit = get_component(ThermalStandard, sys, "Sundance")
    max_power = PSY.get_active_power_limits(unit, u"MW").max
    series(name, values) = PSY.add_time_series!(sys, unit, hourly_series(sys, name, values))
    offer(name, x_max, prices) = PSY.make_market_bid_ts_curve(
        series(name, [PiecewiseStepData([0.0, x_max], [p]) for p in prices]),
        nothing,
        IS.NaturalUnit(),
    )
    zero_cost = fill(LinearFunctionData(0.0), 168)
    # The unit is the cheapest on the first day and the dearest after it.
    PSY.set_operation_cost!(
        unit,
        PSY.MarketBidTimeSeriesCost(;
            minimum_energy_offer = TimeSeriesLinearCurve(series("minimum", zero_cost)),
            start_up = series("start_up", fill((0.0, 0.0, 0.0), 168)),
            shut_down = TimeSeriesLinearCurve(series("shut_down", zero_cost)),
            incremental_offer_curves = offer(
                "offer", max_power, [fill(0.01, 24); fill(1000.0, 144)]),
            decremental_offer_curves = offer("bid", 0.0, zeros(168)),
        ),
    )
    function template()
        thermal_only = POM.PowerOperationsProblemTemplate(
            NetworkModel(CopperPlateNetwork; use_slacks = true))
        set_device_model!(thermal_only, ThermalStandard, ThermalBasicDispatch)
        set_device_model!(thermal_only, PowerLoad, StaticPowerLoad)
        return thermal_only
    end
    out = emulated_results(template, sys)
    power = read_realized_variable(out, ActivePowerVariable, ThermalStandard)
    dispatch = sort(filter(:name => ==(get_name(unit)), power), :DateTime).value
    @test all(>(0.0), dispatch[1:24])
    @test all(iszero, dispatch[25:48])
end

@testset "An emulator updates the branch rating series on a reduced network" begin
    # A low rating puts the flow of the peak hours at the limit.
    factors = [0.4 + 0.0005 * t for t in 1:168]
    sys = branch_rating_system(factors)
    out = emulated_results(branch_rating_template, sys)
    line = first(sort!(collect(get_components(Line, sys)); by = get_name))
    # The two parallel circuits are equal, so the arc rating is twice the member rating.
    limit = 2.0 * PSY.get_rating(line, u"MVA") .* factors[1:48]
    rating = read_realized_parameter(out, BranchRatingTimeSeriesParameter, Line)
    @test sort(rating, :DateTime).value ≈ limit
    flow = read_realized_expression(out, PSI.PTDFBranchFlow, Line)
    arc_flow = sort(filter(:name => ==(only(unique(rating.name))), flow), :DateTime).value
    @test all(abs.(arc_flow) .<= limit .+ 1e-6)
    # The peak hours of the second day.
    @test abs.(arc_flow)[34:47] ≈ limit[34:47]
end

# The reader joins every component that has the series name. An ambiguous component that no
# model uses has two entries there if another component has a stored forecast. It must not
# write a row or stop the update.
@testset "An ambiguous component that no model uses does not stop the update" begin
    sys = static_psb_system(ED_SYSTEM_NAME)
    unused = first(sort!(collect(get_components(PowerLoad, sys)); by = get_name))
    PSY.add_time_series!(
        sys,
        unused,
        forecast_from_static(
            static_series(unused, "max_active_power"),
            24,
            24;
            scale = 9.0,
        ),
    )
    # A forecast that the model does not read, which makes the reader build its forecasts.
    PSY.add_time_series!(
        sys,
        first(get_components(ThermalStandard, sys)),
        forecast_from_static(static_series(unused, "max_active_power"), 24, 24),
    )
    template = hydro_thermal_template(
        NetworkModel(CopperPlateNetwork; use_slacks = true), ThermalBasicDispatch)
    # A model that uses the component fails at build.
    model = named_decision_model(template, sys, "ED", Hour(24), Hour(24))
    models = SimulationModels(; decision_models = [model])
    sim = Simulation(; name = "ambiguous", steps = 1, models,
        sequence = SimulationSequence(; models),
        simulation_folder = mktempdir(; cleanup = true))
    @test_throws IS.ConflictingInputsError build!(
        sim; console_level = Logging.AboveMaxLevel)
    PSY.set_available!(unused, false)
    model = named_decision_model(template, sys, "ED", Hour(24), Hour(24))
    models = SimulationModels(; decision_models = [model])
    sim = run_simulation_case(models, SimulationSequence(; models))
    # The reader of the update holds two entries for the component, and only a lookup fails.
    reader = IOM.get_time_series_reader!(model, IOM.DecisionSeriesType, "max_active_power")
    entries = IS.get_forecast_reader_entries(reader)
    @test count(e -> get_name(e.owner) == get_name(unused), entries) == 2
    @test_throws IS.ConflictingInputsError IS.get_forecast_entry_index(reader, unused)
    out = read_case_results(sim, ("ED",), LOAD_PARAMETERS, THERMAL_POWER)
    check_load_slices(out, "ED $LOAD_KEY", sys, 24, 24)
end

@testset "A horizon longer than the stored forecast fails in the constructor" begin
    sys = one_load_forecast_system(24, Hour(0))
    @test_throws IS.ConflictingInputsError one_load_model(sys; horizon = Hour(48))
end

@testset "A horizon shorter than the interval fails in the simulation" begin
    models = SimulationModels([
        DecisionModel(
            MockOperationProblem;
            horizon = Hour(2),
            interval = Hour(4),
            resolution = Hour(1),
            name = "UC",
        ),
        DecisionModel(
            MockOperationProblem;
            horizon = Hour(2),
            interval = Hour(1),
            resolution = Hour(1),
            name = "ED",
        ),
    ])
    @test_throws "shorter than interval" SimulationSequence(; models)
end

@testset "Interval of a model with one window" begin
    # a stored window with a stored interval shorter than its horizon
    @test model_interval(one_load_forecast_system(48, Hour(24))) == Hour(24)
    # a stored window with a zero interval spans the horizon
    @test model_interval(one_load_forecast_system(24, Hour(0))) == Hour(24)
    # a derived window with a set interval
    @test model_interval(
        one_load_static_system(48); horizon = Hour(48), interval = Hour(24)) == Hour(24)
    # a derived window with interval = horizon
    @test model_interval(
        one_load_static_system(24); horizon = Hour(24), interval = Hour(24)) == Hour(24)
end

@testset "UC, ED and an emulator share one System: $label" for (
    label, build_case, grids, load_name) in SHARED_SYSTEM_CASES
    uc, ed = grids()
    shared = build_case()
    before = serialized_document(shared)
    one = run_three_stage(shared, shared, shared, uc, ed; load_name = load_name)
    @test serialized_document(shared) == before
    separate = run_three_stage(
        build_case(), build_case(), build_case(), uc, ed; load_name = load_name,
    )
    @test keys(one) == keys(separate)
    for key in sort!(collect(keys(one)))
        @test length(one[key]) == length(separate[key])
        @test maximum(abs, one[key] .- separate[key]) == 0.0
    end
end
