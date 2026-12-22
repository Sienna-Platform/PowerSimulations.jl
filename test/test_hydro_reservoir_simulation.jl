@testset "InitialReservoirVolume update between simulation steps" begin
    sys = PSB.build_system(PSITestSystems, "c_sys5_hy_turbine_head")

    template = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetworkModel))
    set_device_model!(template, ThermalStandard, ThermalDispatchNoMin)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    set_device_model!(template, HydroTurbine, HydroTurbineWaterLinearDispatch)
    reservoir_model = DeviceModel(
        HydroReservoir,
        HydroWaterModelReservoir;
        attributes = Dict("hydro_target" => false, "hydro_budget" => false),
    )
    set_device_model!(template, reservoir_model)

    decision_model = DecisionModel(
        template,
        sys;
        name = "UC",
        optimizer = HiGHS_optimizer,
        store_variable_names = true,
        optimizer_solve_log_print = false,
    )
    models = SimulationModels([decision_model])
    sequence = SimulationSequence(;
        models = models,
        ini_cond_chronology = InterProblemChronology(),
    )
    sim = Simulation(;
        name = "hydro_reservoir_sim",
        steps = 2,
        models = models,
        sequence = sequence,
        simulation_folder = mktempdir(; cleanup = true),
    )

    build_out = build!(sim; console_level = Logging.Error)
    @test build_out == PSI.SimulationBuildStatus.BUILT
    execute_out = execute!(sim)
    @test execute_out == PSI.RunStatus.SUCCESSFULLY_FINALIZED

    container = IOM.get_optimization_container(decision_model)
    ic = only(
        IOM.get_initial_condition(
            container,
            POM.InitialReservoirVolume(),
            PSY.HydroReservoir,
        ),
    )
    step2_ic_value = IOM.get_condition(ic)

    results = SimulationResults(sim)
    uc_results = get_decision_problem_results(results, "UC")
    set_system!(uc_results, sys)
    volume = read_realized_variable(
        uc_results,
        "HydroReservoirVolumeVariable__HydroReservoir",
    )
    step1_last_volume = volume[24, "value"]

    @test isapprox(step2_ic_value, step1_last_volume; atol = 1e-6)
end

function _two_step_simulation(template, sys::PSY.System, name::String)
    decision_model = DecisionModel(
        template,
        sys;
        name = "ED",
        optimizer = HiGHS_optimizer,
        store_variable_names = true,
        optimizer_solve_log_print = false,
    )
    models = SimulationModels([decision_model])
    sequence = SimulationSequence(;
        models = models,
        ini_cond_chronology = InterProblemChronology(),
    )
    sim = Simulation(;
        name = name,
        steps = 2,
        models = models,
        sequence = sequence,
        simulation_folder = mktempdir(; cleanup = true),
    )
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    @test execute!(sim) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    return sim, decision_model
end

# The step-2 initial power is the realized power of the last step-1 period.
function _test_initial_power_update(sim, decision_model, sys, ::Type{T}) where {T}
    container = IOM.get_optimization_container(decision_model)
    ic = only(IOM.get_initial_condition(container, POM.DevicePower(), T))
    ed_results = get_decision_problem_results(SimulationResults(sim), "ED")
    set_system!(ed_results, sys)
    power = read_realized_variable(ed_results, "ActivePowerVariable__$(nameof(T))")
    last_power = power[24, "value"] / PSY.get_base_power(sys)
    @test isapprox(IOM.get_condition(ic), last_power; atol = 1e-6)
    return last_power
end

# One constant value per forecast window, so a row that keeps the step-1 value is visible.
function _set_step_series!(sys, component, name, step_values; labels...)
    data = SortedDict{Dates.DateTime, Vector{Float64}}()
    for (t, v) in zip(PSY.get_forecast_initial_times(sys), step_values)
        data[t] = fill(v, 24)
    end
    remove_time_series!(sys, Deterministic, component, name)
    add_time_series!(sys, component, Deterministic(name, data, Hour(1); labels...))
    return
end

# Two daily steps of the energy reservoir, optionally with one value per step for the
# inflow, budget or target series. Returns the realized level (MWh) and turbine power (MW).
function _energy_reservoir_two_steps(; inflow = nothing, budget = nothing, target = nothing)
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_hy_turbine_energy"))
    res = only(get_components(HydroReservoir, sys))
    isnothing(inflow) || _set_step_series!(sys, res, "inflow", inflow; PSB.ENERGY_FLOW...)
    isnothing(budget) ||
        _set_step_series!(sys, res, "hydro_budget", budget; PSB.ENERGY_BUDGET...)
    isnothing(target) || _set_step_series!(
        sys,
        res,
        "storage_target",
        target;
        PSB.reservoir_level_labels(res)...,
    )
    template = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetworkModel))
    set_device_model!(template, ThermalStandard, ThermalDispatchNoMin)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    set_device_model!(template, HydroTurbine, HydroTurbineEnergyDispatch)
    set_device_model!(
        template,
        DeviceModel(
            HydroReservoir,
            HydroEnergyModelReservoir;
            attributes = Dict{String, Any}(
                "energy_target" => !isnothing(target),
                "hydro_budget" => !isnothing(budget),
            ),
        ),
    )
    sim, model = _two_step_simulation(template, sys, "hydro_energy_sim")
    # Parameters are updated in place, not rebuilt.
    @test !IOM.get_rebuild_model(model)
    results = get_decision_problem_results(SimulationResults(sim), "ED")
    set_system!(results, sys)
    energy = read_realized_variable(results, "EnergyVariable__HydroReservoir")[!, "value"]
    power = read_realized_variable(results, "ActivePowerVariable__HydroTurbine")[!, "value"]
    return (; sys, model, energy, power)
end

@testset "InitialEnergyLevel update between simulation steps" begin
    (; sys, model, energy) = _energy_reservoir_two_steps()
    # Control: the level moved away from the data, so the build default cannot pass.
    res = only(get_components(HydroReservoir, sys))
    data_level = get_initial_level(res) * get_storage_level_limits(res).max
    @test abs(energy[24] - data_level) > 1.0
    container = IOM.get_optimization_container(model)
    ic = only(
        IOM.get_initial_condition(container, POM.InitialEnergyLevel(), HydroReservoir),
    )
    @test isapprox(IOM.get_condition(ic), energy[24] / PSY.get_base_power(sys); atol = 1e-6)
end

@testset "Energy reservoir inflow follows the series between steps" begin
    (; energy, power) = _energy_reservoir_two_steps(; inflow = (100.0, 0.0))
    @test sum(power[1:24]) > 1.0
    # With no inflow in step 2 the reservoir cannot give out more than it held.
    @test energy[48] + sum(power[25:48]) <= energy[24] + 1e-3
end

@testset "Energy reservoir budget follows the series between steps" begin
    (; power) =
        _energy_reservoir_two_steps(; inflow = (100.0, 100.0), budget = (100.0, 0.0))
    @test sum(power[1:24]) > 1.0
    @test sum(power[25:48]) <= 1e-3
end

@testset "Energy reservoir target follows the series between steps" begin
    (; energy) =
        _energy_reservoir_two_steps(; inflow = (100.0, 100.0), target = (1000.0, 3000.0))
    @test energy[24] >= 1000.0 - 1e-3
    @test energy[48] >= 3000.0 - 1e-3
end

@testset "hydro dispatch with ramps runs two simulation steps" begin
    sys = deepcopy(
        PSB.build_system(PSITestSystems, "c_sys5_hy"; add_single_time_series = true),
    )
    transform_single_time_series!(sys, Hour(24), Hour(24))
    hy = only(get_components(HydroDispatch, sys))
    set_ramp_limits!(hy, (up = 0.01u"SU/minute", down = 0.01u"SU/minute"))

    template = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetworkModel))
    set_device_model!(template, ThermalStandard, ThermalBasicDispatch)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    set_device_model!(template, HydroDispatch, HydroDispatchRunOfRiver)

    sim, decision_model = _two_step_simulation(template, sys, "hydro_ramp_sim")
    container = IOM.get_optimization_container(decision_model)
    @test !isempty(
        IOM.get_constraint(
            container,
            IOM.ConstraintKey(RampConstraint, HydroDispatch, "up"),
        ),
    )
    _test_initial_power_update(sim, decision_model, sys, HydroDispatch)
end

# With a reservation, the pump generation is 0 while it pumps, below its minimum power.
# The generation cost sets the last step-1 power: 0 below the minimum power (the unit
# pumps or idles) with a high cost, and inside the limits with the fixture cost of 0.
const _PUMP_GENERATION_COSTS = (1.0e4, 0.0)

@testset "pump with a reservation and Pmin runs two steps: cost $(cost)" for cost in
                                                                             _PUMP_GENERATION_COSTS
    sys = deepcopy(
        PSB.build_system(
            PSITestSystems,
            "c_sys5_hydro_pump_energy";
            add_single_time_series = true,
        ),
    )
    transform_single_time_series!(sys, Hour(24), Hour(24))
    pump = only(get_components(HydroPumpTurbine, sys))
    set_active_power_setpoint!(pump, 0.0u"SU")
    set_active_power_limits!(pump, (min = 0.5u"SU", max = 2.0u"SU"))
    set_operation_cost!(
        pump,
        HydroGenerationCost(CostCurve(LinearCurve(cost)), 0.0),
    )

    template = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetworkModel))
    set_device_model!(template, ThermalStandard, ThermalBasicDispatch)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    set_device_model!(
        template,
        DeviceModel(
            HydroPumpTurbine,
            HydroPumpEnergyDispatch;
            attributes = Dict{String, Any}("reservation" => true),
        ),
    )

    sim, decision_model = _two_step_simulation(template, sys, "pump_reservation_sim")
    last_power = _test_initial_power_update(sim, decision_model, sys, HydroPumpTurbine)
    if iszero(cost)
        @test 0.5 - 1e-6 <= last_power <= 2.0 + 1e-6
    else
        @test isapprox(last_power, 0.0; atol = 1e-6)
    end
    # The step-2 reservation status is the realized one of the last step-1 period: 1 when
    # the pump generates, 0 when it pumps or idles.
    container = IOM.get_optimization_container(decision_model)
    ic = only(
        IOM.get_initial_condition(container, DeviceReservationStatus(), HydroPumpTurbine),
    )
    ed_results = get_decision_problem_results(SimulationResults(sim), "ED")
    set_system!(ed_results, sys)
    reservation =
        read_realized_variable(ed_results, "ReservationVariable__HydroPumpTurbine")
    @test isapprox(IOM.get_condition(ic), reservation[24, "value"]; atol = 1e-6)
    @test isapprox(IOM.get_condition(ic), iszero(cost) ? 1.0 : 0.0; atol = 1e-6)
end
