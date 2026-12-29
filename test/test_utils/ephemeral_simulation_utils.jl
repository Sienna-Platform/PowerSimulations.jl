# Simulation cases for Systems that hold SingleTimeSeries, alone or beside forecasts.
const UC_SYSTEM_NAME = "5_bus_hydro_uc_sys"
const ED_SYSTEM_NAME = "5_bus_hydro_ed_sys"

function static_psb_system(name)
    sys = PSB.build_system(PSB.PSISystems, name)
    PSY.remove_time_series!(sys, IS.DeterministicSingleTimeSeries)
    return sys
end

# The serialized document: every component field and every time series catalog row.
function serialized_document(sys)
    path = joinpath(mktempdir(; cleanup = true), "case.json")
    PSY.to_file(sys, path)
    return read(path, String)
end

function hydro_thermal_template(network, thermal; reserve = false)
    template = POM.PowerOperationsProblemTemplate(network)
    set_device_model!(template, ThermalStandard, thermal)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    set_device_model!(template, HydroDispatch, HydroDispatchRunOfRiver)
    if reserve
        set_service_model!(
            template,
            ServiceModel(OnlineReserve{ReserveUp}, RangeReserve; use_slacks = true),
        )
    end
    return template
end

function named_decision_model(template, sys, name, horizon, interval)
    return DecisionModel(
        template,
        sys;
        name = name,
        optimizer = HiGHS_optimizer,
        horizon = horizon,
        interval = interval,
        store_variable_names = true,
    )
end

function run_simulation_case(models, sequence; steps = 3)
    sim = Simulation(;
        name = "ephemeral",
        steps = steps,
        models = models,
        sequence = sequence,
        simulation_folder = mktempdir(; cleanup = true),
    )
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    @test execute!(sim; enable_progress_bar = false) ==
          PSI.RunStatus.SUCCESSFULLY_FINALIZED
    return sim
end

# Every execution's objective and every horizon step of the requested entries.
function read_case_results(sim, names, parameters, variables)
    results = SimulationResults(sim)
    out = Dict{String, Any}()
    for name in names
        res = get_decision_problem_results(results, name)
        stats = read_optimizer_stats(res)
        out["$name objective"] = collect(stats.objective_value)
        for (P, D) in parameters
            out["$name $(nameof(P)) $(nameof(D))"] =
                flatten_by_time(read_parameter(res, P, D))
        end
        for (V, D) in variables
            out["$name $(nameof(V)) $(nameof(D))"] =
                flatten_by_time(read_variable(res, V, D))
        end
    end
    return out
end

function flatten_by_time(by_time)
    values = Float64[]
    for t in sort!(collect(keys(by_time)))
        append!(values, sort(by_time[t], [:DateTime, :name]).value)
    end
    return values
end

const LOAD_PARAMETERS = (
    (ActivePowerTimeSeriesParameter, PowerLoad),
    (ActivePowerTimeSeriesParameter, HydroDispatch),
)
const THERMAL_POWER = ((ActivePowerVariable, ThermalStandard),)

# UC and ED with different horizon and interval, with a commitment feedforward.
function run_two_stage(uc_sys, ed_sys, ed_horizon, ed_interval)
    uc = named_decision_model(
        hydro_thermal_template(
            NetworkModel(CopperPlateNetwork; use_slacks = true),
            ThermalBasicUnitCommitment; reserve = true),
        uc_sys, "UC", Hour(48), Hour(24))
    ed = named_decision_model(
        hydro_thermal_template(
            NetworkModel(CopperPlateNetwork; use_slacks = true),
            ThermalBasicDispatch,
        ),
        ed_sys, "ED", ed_horizon, ed_interval)
    models = SimulationModels(; decision_models = [uc, ed])
    feedforwards = Dict(
        "ED" => [
            SemiContinuousFeedforward(;
                component_type = ThermalStandard,
                source = OnVariable,
                affected_values = [ActivePowerVariable],
            ),
        ],
    )
    sequence = SimulationSequence(;
        models = models,
        feedforwards = feedforwards,
        ini_cond_chronology = InterProblemChronology(),
    )
    return run_simulation_case(models, sequence)
end

function two_stage_results(uc_sys, ed_sys, ed_horizon, ed_interval)
    sim = run_two_stage(uc_sys, ed_sys, ed_horizon, ed_interval)
    return read_case_results(sim, ("UC", "ED"), LOAD_PARAMETERS, THERMAL_POWER)
end

# One ED model with 24 h windows.
function single_stage_results(template, sys, parameters)
    model = named_decision_model(template, sys, "ED", Hour(24), Hour(24))
    models = SimulationModels(; decision_models = [model])
    sim = run_simulation_case(models, SimulationSequence(; models))
    return read_case_results(sim, ("ED",), parameters, THERMAL_POWER)
end

function hourly_series(sys, name, values; kwargs...)
    stamps = collect(range(DateTime("2020-01-01"); step = Hour(1), length = length(values)))
    return IS.SingleTimeSeries(name, TimeArray(stamps, values); kwargs...)
end

function fuel_cost_system(prices = [1.0 + 0.1 * t for t in 1:168])
    sys = static_psb_system(UC_SYSTEM_NAME)
    unit = first(sort!(collect(get_components(ThermalStandard, sys)); by = get_name))
    key = PSY.add_time_series!(sys, unit, hourly_series(sys, "fuel_cost", prices))
    cost = PSY.get_operation_cost(unit)
    PSY.set_operation_cost!(
        unit,
        PSY.ThermalGenerationCost(;
            variable_operation_cost = PSY.EnergyInputCurve(;
                value_curve = PSY.LinearCurve(5.0),
                energy_input_units = PSY.MMBtu,
                energy_input_cost_time_series = key,
                energy_input_cost_units = u"USD" / PSY.MMBtu,
            ),
            fixed = PSY.get_fixed(cost),
            start_up = PSY.get_start_up(cost),
            shut_down = PSY.get_shut_down(cost),
        ),
    )
    return sys
end

function parallel_line(line)
    return Line(;
        name = get_name(line) * "_copy",
        available = true,
        arc = PSY.get_arc(line),
        r = PSY.get_r(line, u"SU"),
        x = PSY.get_x(line, u"SU"),
        b = PSY.get_b(line, u"SU"),
        rating = PSY.get_rating(line, u"SU"),
        angle_limits = PSY.get_angle_limits(line),
        g = PSY.get_g(line, u"SU"),
        input_basis = u"CU",
    )
end

# A parallel circuit makes a reduced arc, so the rating update runs through the catalog.
function branch_rating_system(factors = [0.5 + 0.002 * t for t in 1:168])
    sys = static_psb_system(UC_SYSTEM_NAME)
    line = first(sort!(collect(get_components(Line, sys)); by = get_name))
    parallel = parallel_line(line)
    PSY.add_component!(sys, parallel)
    # A reduced arc takes the series of one member.
    rating = PSY.get_rating(line, u"MVA")
    PSY.add_time_series!(
        sys,
        line,
        hourly_series(
            sys,
            "dynamic_line_rating",
            factors .* rating;
            PSB.natural_units("apparent_power", "MVA")...,
        ),
    )
    return sys
end

function branch_rating_template()
    template =
        hydro_thermal_template(
            NetworkModel(PTDFNetwork; use_slacks = true),
            ThermalBasicDispatch,
        )
    set_device_model!(
        template,
        DeviceModel(Line, StaticBranch;
            time_series_names = Dict(
                BranchRatingTimeSeriesParameter => "dynamic_line_rating",
            )),
    )
    return template
end

# A decision model and an emulator on one System, with the same template.
function emulated_results(template, sys; rebuild_model = false)
    model = named_decision_model(template(), sys, "ED", Hour(24), Hour(24))
    emulator = EmulationModel(
        template(), sys; name = "EM", optimizer = HiGHS_optimizer, resolution = Hour(1),
        rebuild_model = rebuild_model, store_variable_names = true)
    models =
        SimulationModels(; decision_models = [model], emulation_model = emulator)
    sequence = SimulationSequence(;
        models = models, ini_cond_chronology = InterProblemChronology())
    sim = run_simulation_case(models, sequence; steps = 2)
    return get_emulation_problem_results(SimulationResults(sim))
end

# ---- Mixed data: forecasts for some components, static series for others ----------------

# A native forecast with the values of `series`, in windows of `horizon` every `interval`.
function forecast_from_static(series, horizon::Int, interval::Int; scale = 1.0)
    data = scale .* TimeSeries.values(IS.get_data(series))
    resolution = IS.get_resolution(series)
    start = IS.get_initial_timestamp(series)
    windows = Dict(
        start + k * interval * resolution =>
            data[(k * interval + 1):(k * interval + horizon)] for
        k in 0:div(length(data) - horizon, interval)
    )
    return PSY.Deterministic(
        IS.get_name(series),
        windows,
        resolution,
        interval * resolution;
        units = IS.get_units(series),
        quantity_kind = IS.get_quantity_kind(series),
        per_unit_of = IS.get_per_unit_of(series),
    )
end

static_series(component, name) =
    PSY.get_time_series(PSY.SingleTimeSeries, component, name)

# Loads: two with a forecast only (the second with scaled values), one static only. Hydro is static and
# the reserve requirement a forecast. With `reference` every series the model reads is also a
# native forecast with the same values.
function mixed_data_system(name, horizon, interval; reference = false)
    sys = static_psb_system(name)
    first_load, second_load, static_load =
        sort!(collect(get_components(PowerLoad, sys)); by = get_name)
    forecasts = Any[
        (first_load, "max_active_power", 1.0),
        (second_load, "max_active_power", 0.9),
    ]
    for reserve in get_components(OnlineReserve{ReserveUp}, sys)
        if PSY.has_time_series(reserve, "requirement")
            push!(forecasts, (reserve, "requirement", 1.0))
        end
    end
    if reference
        push!(forecasts, (static_load, "max_active_power", 1.0))
        for hydro in get_components(HydroDispatch, sys)
            push!(forecasts, (hydro, "max_active_power", 1.0))
        end
    end
    for (component, series_name, scale) in forecasts
        forecast = forecast_from_static(
            static_series(component, series_name), horizon, interval; scale = scale)
        PSY.add_time_series!(sys, component, forecast)
    end
    # one type per name: a component with a forecast keeps no static series
    for (component, series_name, _) in forecasts
        PSY.remove_time_series!(sys, PSY.SingleTimeSeries, component, series_name)
    end
    return sys
end

function mixed_data_results(; reference = false)
    uc_sys = mixed_data_system(UC_SYSTEM_NAME, 48, 24; reference = reference)
    ed_sys = mixed_data_system(ED_SYSTEM_NAME, 4, 1; reference = reference)
    return two_stage_results(uc_sys, ed_sys, Hour(4), Hour(1))
end

# ---- Single-window systems --------------------------------------------------------------

# One bus, one unit and one load without time series.
function one_load_base()
    sys = PSY.System(100.0)
    bus = PSY.ACBus(; number = 1, name = "bus1", available = true,
        bustype = PSY.ACBusTypes.REF,
        voltage_limits = (min = 0.9, max = 1.1), base_voltage = 230.0,
        input_basis = u"CU")
    PSY.add_component!(sys, bus)
    PSY.add_component!(sys,
        PSY.ThermalStandard(; name = "gen1", available = true,
            status = PSY.OperationalStates.ONLINE, bus, active_power_setpoint = 1.0,
            reactive_power_setpoint = 0.0, rating = 2.0,
            active_power_limits = (min = 0.0, max = 2.0),
            reactive_power_limits = nothing, ramp_limits = nothing,
            operation_cost = PSY.ThermalGenerationCost(;
                variable_operation_cost = PSY.CostCurve(PSY.LinearCurve(20.0)),
                fixed = 0.0, start_up = 0.0, shut_down = 0.0),
            base_power = 100.0, prime_mover_type = PSY.PrimeMovers.CT,
            fuel = PSY.ThermalFuels.NATURAL_GAS, input_basis = u"CU"))
    load = PSY.PowerLoad(; name = "load1", available = true, bus, active_power = 1.0,
        reactive_power = 0.0, base_power = 100.0, max_active_power = 1.0,
        max_reactive_power = 0.0, input_basis = u"CU")
    PSY.add_component!(sys, load)
    return sys, load
end

function hourly_load_series(hours)
    stamps = collect(range(DateTime("2024-01-01"); step = Hour(1), length = hours))
    return IS.SingleTimeSeries(
        "max_active_power",
        TimeArray(stamps, [0.6 + 0.01 * t for t in 1:hours]);
        PSB.component_base("active_power")...)
end

# `hours` of hourly load as a static series.
function one_load_static_system(hours)
    sys, load = one_load_base()
    PSY.add_time_series!(sys, load, hourly_load_series(hours))
    return sys
end

# `hours` of hourly load as one stored forecast window.
function one_load_forecast_system(hours, interval)
    sys, load = one_load_base()
    series = hourly_load_series(hours)
    PSY.add_time_series!(
        sys,
        load,
        PSY.Deterministic(
            "max_active_power",
            Dict(
                IS.get_initial_timestamp(series) =>
                    TimeSeries.values(IS.get_data(series)),
            ),
            Hour(1),
            interval;
            units = IS.get_units(series),
            quantity_kind = IS.get_quantity_kind(series),
            per_unit_of = IS.get_per_unit_of(series),
        ),
    )
    return sys
end

function one_load_model(sys; kwargs...)
    template = POM.PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetwork))
    set_device_model!(template, ThermalStandard, ThermalBasicDispatch)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    return DecisionModel(
        template, sys; name = "UC", optimizer = HiGHS_optimizer, kwargs...)
end

# The interval PSI uses for one model over `sys`.
function model_interval(sys; kwargs...)
    models = SimulationModels(; decision_models = [one_load_model(sys; kwargs...)])
    return PSI.determine_intervals(models)[:UC]
end

# ---- UC, ED and an emulator, on one System object or on separate ones --------------------

const ACTUAL_LOAD_NAME = "max_active_power_actual"

function emulator_template(load_name)
    template = POM.PowerOperationsProblemTemplate(
        NetworkModel(CopperPlateNetwork; use_slacks = true))
    set_device_model!(template, ThermalStandard, ThermalBasicDispatch)
    set_device_model!(
        template,
        DeviceModel(PowerLoad, StaticPowerLoad;
            time_series_names = Dict{Any, String}(
                ActivePowerTimeSeriesParameter => load_name)),
    )
    set_device_model!(template, HydroDispatch, HydroDispatchRunOfRiver)
    return template
end

# `uc` and `ed` are (horizon, interval, resolution) of the decision models.
function run_three_stage(uc_sys, ed_sys, em_sys, uc, ed; load_name = "max_active_power")
    function decision(thermal, sys, name, grid)
        template = hydro_thermal_template(
            NetworkModel(CopperPlateNetwork; use_slacks = true), thermal)
        return DecisionModel(
            template, sys; name = name, optimizer = HiGHS_optimizer,
            horizon = grid.horizon, interval = grid.interval,
            resolution = grid.resolution, store_variable_names = true)
    end
    uc_model = decision(ThermalBasicUnitCommitment, uc_sys, "UC", uc)
    ed_model = decision(ThermalBasicDispatch, ed_sys, "ED", ed)
    emulator = EmulationModel(
        emulator_template(load_name), em_sys; name = "EM",
        optimizer = HiGHS_optimizer, resolution = ed.resolution,
        store_variable_names = true)
    models = SimulationModels(;
        decision_models = [uc_model, ed_model], emulation_model = emulator)
    feedforwards = Dict(
        "ED" => [
            SemiContinuousFeedforward(;
                component_type = ThermalStandard,
                source = OnVariable,
                affected_values = [ActivePowerVariable],
            ),
        ],
    )
    sequence = SimulationSequence(;
        models = models,
        feedforwards = feedforwards,
        ini_cond_chronology = InterProblemChronology(),
    )
    sim = run_simulation_case(models, sequence; steps = 2)
    out = read_case_results(sim, ("UC", "ED"), LOAD_PARAMETERS, THERMAL_POWER)
    emulation = get_emulation_problem_results(SimulationResults(sim))
    for (P, C) in LOAD_PARAMETERS
        out["EM $(nameof(P)) $(nameof(C))"] =
            sort(read_realized_parameter(emulation, P, C), [:DateTime, :name]).value
    end
    out["EM power"] =
        sort(
            read_realized_variable(emulation, ActivePowerVariable, ThermalStandard),
            [:DateTime, :name],
        ).value
    return out
end

window_grid(horizon, interval, resolution = Hour(1)) =
    (horizon = horizon, interval = interval, resolution = resolution)

# a. static series only
static_only_system() = static_psb_system(ED_SYSTEM_NAME)
one_resolution_grids() = (window_grid(Hour(48), Hour(24)), window_grid(Hour(4), Hour(1)))

# b. loads with stored forecasts, and their actual data under a second name
function forecast_and_actual_system()
    sys = static_psb_system(ED_SYSTEM_NAME)
    for load in sort!(collect(get_components(PowerLoad, sys)); by = get_name)
        series = static_series(load, "max_active_power")
        for (horizon, interval) in ((48, 24), (4, 1))
            PSY.add_time_series!(sys, load, forecast_from_static(series, horizon, interval))
        end
        PSY.add_time_series!(
            sys,
            load,
            IS.SingleTimeSeries(
                ACTUAL_LOAD_NAME,
                TimeArray(
                    TimeSeries.timestamp(IS.get_data(series)),
                    0.95 .* TimeSeries.values(IS.get_data(series)),
                );
                PSB.component_base("active_power")...,
            ),
        )
        PSY.remove_time_series!(
            sys, PSY.SingleTimeSeries, load, "max_active_power")
    end
    return sys
end

# c. the same names at 1 hour and at 15 minutes
function two_resolution_system()
    sys = static_psb_system(ED_SYSTEM_NAME)
    name = "max_active_power"
    for component in collect(get_components(Component, sys))
        PSY.has_time_series(component, IS.SingleTimeSeries, name) || continue
        series = static_series(component, name)
        hourly = TimeSeries.values(IS.get_data(series))
        fine =
            repeat(hourly; inner = 4) .* repeat([0.98, 0.99, 1.01, 1.02], length(hourly))
        stamps = collect(
            range(IS.get_initial_timestamp(series); step = Minute(15),
                length = length(fine)))
        PSY.add_time_series!(
            sys,
            component,
            IS.SingleTimeSeries(
                name,
                TimeArray(stamps, fine);
                PSB.component_base("active_power")...,
            ),
        )
    end
    return sys
end
two_resolution_grids() =
    (window_grid(Hour(48), Hour(24)), window_grid(Hour(2), Hour(1), Minute(15)))

const SHARED_SYSTEM_CASES = (
    ("static series only", static_only_system, one_resolution_grids, "max_active_power"),
    (
        "forecasts and actuals",
        forecast_and_actual_system,
        one_resolution_grids,
        ACTUAL_LOAD_NAME,
    ),
    ("two resolutions", two_resolution_system, two_resolution_grids,
        "max_active_power"),
)
