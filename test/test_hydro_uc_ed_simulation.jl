function _run_uc_ed_simulation(
    template_uc,
    sys_uc,
    template_ed,
    sys_ed,
    name;
    feedforwards = Dict{String, Vector{<:IOM.AbstractAffectFeedforward}}(),
    steps = 2,
)
    models = SimulationModels(;
        decision_models = [
            DecisionModel(
                template_uc,
                sys_uc;
                name = "UC",
                optimizer = HiGHS_optimizer,
                store_variable_names = true,
                optimizer_solve_log_print = false,
            ),
            DecisionModel(
                template_ed,
                sys_ed;
                name = "ED",
                optimizer = HiGHS_optimizer,
                store_variable_names = true,
                optimizer_solve_log_print = false,
            ),
        ],
    )
    sequence = SimulationSequence(;
        models = models,
        feedforwards = feedforwards,
        ini_cond_chronology = InterProblemChronology(),
    )
    sim = Simulation(;
        name = name,
        steps = steps,
        models = models,
        sequence = sequence,
        simulation_folder = mktempdir(; cleanup = true),
    )
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    @test execute!(sim) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    return sim
end

function _model_container(sim, name::Symbol)
    model = PSI.get_simulation_model(PSI.get_models(sim), name)
    return IOM.get_optimization_container(model)
end

function _model_results(sim, name::String, sys::PSY.System)
    results = get_decision_problem_results(SimulationResults(sim), name)
    set_system!(results, sys)
    return results
end

function _pump_template(formulation)
    template = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetworkModel))
    set_device_model!(template, ThermalStandard, ThermalBasicDispatch)
    set_device_model!(template, PowerLoad, StaticPowerLoad)
    set_device_model!(
        template,
        DeviceModel(
            HydroPumpTurbine,
            formulation;
            attributes = Dict{String, Any}("reservation" => true),
        ),
    )
    return template
end

# The pump is a free generator: with cost 0 it generates every hour, with 1e4 never. The
# cost difference stands for a day-ahead plan that real time does not follow.
@testset "pump committed in the UC and dispatched in the ED: UC cost $(uc_cost), ED cost $(ed_cost)" for (
    uc_cost,
    ed_cost,
) in (
    (0.0, 1.0e4),
    (1.0e4, 0.0),
)
    sys_uc = deepcopy(
        PSB.build_system(
            PSITestSystems,
            "c_sys5_hydro_pump_energy";
            add_single_time_series = true,
        ),
    )
    sys_ed = deepcopy(sys_uc)
    transform_single_time_series!(sys_uc, Hour(24), Hour(24))
    transform_single_time_series!(sys_ed, Hour(1), Hour(1))
    for (sys, cost) in ((sys_uc, uc_cost), (sys_ed, ed_cost))
        pump = only(get_components(HydroPumpTurbine, sys))
        set_active_power!(pump, 0.0u"SU")
        set_active_power_limits!(pump, (min = 0.5u"SU", max = 2.0u"SU"))
        set_operation_cost!(pump, HydroGenerationCost(CostCurve(LinearCurve(cost)), 0.0))
    end
    # With a pump-side minimum, on = 1 forces generation or pumping, so the UC status
    # follows the cost. The ED keeps the fixture minimum of 0 and can idle.
    set_active_power_limits_pump!(
        only(get_components(HydroPumpTurbine, sys_uc)),
        (min = 0.5u"SU", max = 2.0u"SU"),
    )

    sim = _run_uc_ed_simulation(
        _pump_template(HydroPumpEnergyCommitment),
        sys_uc,
        _pump_template(HydroPumpEnergyDispatch),
        sys_ed,
        "pump_uc_ed_sim",
    )

    status = read_realized_variable(
        _model_results(sim, "UC", sys_uc),
        "OnVariable__HydroPumpTurbine",
    )[
        !,
        "value",
    ]
    power = read_realized_variable(
        _model_results(sim, "ED", sys_ed),
        "ActivePowerVariable__HydroPumpTurbine",
    )[
        !,
        "value",
    ]
    base_power = PSY.get_base_power(sys_ed)
    @test length(power) == 48
    if iszero(uc_cost)
        @test all(x -> isapprox(x, 1.0; atol = 1e-6), status)
        @test all(x -> isapprox(x, 0.0; atol = 1e-6), power)
    else
        @test all(x -> isapprox(x, 0.0; atol = 1e-6), status)
        @test all(>=(0.5 * base_power - 1e-6), power)
    end
    # The last ED execution read the power that the execution before it wrote.
    ic = only(
        IOM.get_initial_condition(
            _model_container(sim, :ED),
            POM.DevicePower(),
            HydroPumpTurbine,
        ),
    )
    @test isapprox(IOM.get_condition(ic), power[47] / base_power; atol = 1e-6)
end

@testset "ReservoirLimitFeedforward from the UC power bounds the ED hydro energy" begin
    sys_uc = PSB.build_system(PSITestSystems, "c_sys5_hy_uc")
    sys_ed = PSB.build_system(PSITestSystems, "c_sys5_hy_ed")
    @test PSY.get_forecast_horizon(sys_ed) == Hour(1)
    @test PSY.get_time_series_resolutions(sys_ed) == [Minute(5)]

    template_uc = get_template_basic_uc_simulation()
    template_ed = get_template_nomin_ed_simulation()
    set_device_model!(template_ed, InterruptiblePowerLoad, StaticPowerLoad)
    set_network_model!(
        template_ed,
        NetworkModel(CopperPlateNetworkModel; use_slacks = true),
    )
    feedforwards = Dict(
        "ED" => [
            SemiContinuousFeedforward(;
                component_type = ThermalStandard,
                source = OnVariable,
                affected_values = [ActivePowerVariable],
            ),
            ReservoirLimitFeedforward(;
                component_type = HydroTurbine,
                source = ActivePowerVariable,
                affected_values = [ActivePowerVariable],
                number_of_periods = 12,
            ),
        ],
    )
    sim = _run_uc_ed_simulation(
        template_uc,
        sys_uc,
        template_ed,
        sys_ed,
        "reservoir_limit_sim";
        feedforwards = feedforwards,
    )
    @test !isempty(
        IOM.get_constraint(
            _model_container(sim, :ED),
            IOM.ConstraintKey(
                FeedforwardIntegralLimitConstraint,
                HydroTurbine,
                "ActivePowerVariableintegral",
            ),
        ),
    )

    wide = (; table_format = TableFormat.WIDE)
    uc_power = read_realized_variable(
        _model_results(sim, "UC", sys_uc),
        "ActivePowerVariable__HydroTurbine";
        wide...,
    )
    ed_results = _model_results(sim, "ED", sys_ed)
    ed_power =
        read_realized_variable(ed_results, "ActivePowerVariable__HydroTurbine"; wide...)
    limit =
        read_realized_parameter(
            ed_results,
            "ReservoirLimitParameter__HydroTurbine";
            wide...,
        )
    names = PSY.get_name.(get_components(HydroTurbine, sys_ed))
    @test nrow(uc_power) == 48
    @test nrow(ed_power) == 48 * 12
    binds = false
    for name in names, h in 1:48
        block = (12 * (h - 1) + 1):(12 * h)
        planned = uc_power[h, name]
        @test sum(ed_power[block, name]) <= 12 * planned + 1e-4
        @test all(x -> isapprox(x, planned; atol = 1e-6), limit[block, name])
        binds |=
            planned > 1e-3 &&
            isapprox(sum(ed_power[block, name]), 12 * planned; atol = 1e-4)
    end
    @test binds
end

@testset "WaterLevelBudgetFeedforward from the UC outflow bounds the ED outflow" begin
    sys_uc = deepcopy(
        PSB.build_system(
            PSITestSystems,
            "c_sys5_hy_turbine_head";
            add_single_time_series = true,
        ),
    )
    sys_ed = deepcopy(sys_uc)
    transform_single_time_series!(sys_uc, Hour(24), Hour(24))
    transform_single_time_series!(sys_ed, Hour(1), Hour(1))

    function water_template()
        template = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetworkModel))
        set_device_model!(template, ThermalStandard, ThermalDispatchNoMin)
        set_device_model!(template, PowerLoad, StaticPowerLoad)
        set_device_model!(template, HydroTurbine, HydroTurbineWaterLinearDispatch)
        set_device_model!(
            template,
            DeviceModel(
                HydroReservoir,
                HydroWaterModelReservoir;
                attributes = Dict("hydro_target" => false, "hydro_budget" => false),
            ),
        )
        return template
    end
    feedforwards = Dict(
        "ED" => [
            WaterLevelBudgetFeedforward(;
                component_type = HydroReservoir,
                source = TotalHydroFlowRateReservoirOutgoing,
                affected_values = [WaterLevelBudgetParameter],
            ),
        ],
    )
    sim = _run_uc_ed_simulation(
        water_template(),
        sys_uc,
        water_template(),
        sys_ed,
        "water_budget_sim";
        feedforwards = feedforwards,
    )
    @test !isempty(
        IOM.get_constraint(
            _model_container(sim, :ED),
            IOM.ConstraintKey(FeedForwardWaterLevelBudgetConstraint, HydroReservoir),
        ),
    )

    key = "TotalHydroFlowRateReservoirOutgoing__HydroReservoir"
    uc_outflow = read_realized_expression(_model_results(sim, "UC", sys_uc), key)
    ed_results = _model_results(sim, "ED", sys_ed)
    ed_outflow = read_realized_expression(ed_results, key)
    budget = read_realized_parameter(
        ed_results,
        "WaterLevelBudgetParameter__HydroReservoir",
    )
    @test nrow(uc_outflow) == nrow(ed_outflow) == nrow(budget) == 48
    @test all(ed_outflow[!, "value"] .<= uc_outflow[!, "value"] .+ 1e-6)
    @test all(isapprox.(budget[!, "value"], uc_outflow[!, "value"]; atol = 1e-6))
end

# POM issue 541 item 3: a dispatch model takes the hydro status from the UC.
@testset "hydro dispatch gated by the UC status through SemiContinuousFeedforward" begin
    sys_uc = deepcopy(
        PSB.build_system(PSITestSystems, "c_sys5_hy"; add_single_time_series = true),
    )
    sys_ed = deepcopy(sys_uc)
    transform_single_time_series!(sys_uc, Hour(24), Hour(24))
    transform_single_time_series!(sys_ed, Hour(1), Hour(1))
    # A 180 MW minimum is above the 600 MW unit's profile in some hours, so the UC turns it
    # off there. The ramp sits between the largest on-hour change and the IOM skip threshold.
    for sys in (sys_uc, sys_ed)
        hy = only(get_components(HydroDispatch, sys))
        set_active_power_limits!(hy, (min = 1.8u"SU", max = 6.0u"SU"))
        set_ramp_limits!(hy, (up = 0.065u"SU/minute", down = 0.065u"SU/minute"))
    end

    template_uc = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetworkModel))
    set_device_model!(template_uc, ThermalStandard, ThermalBasicUnitCommitment)
    set_device_model!(template_uc, PowerLoad, StaticPowerLoad)
    set_device_model!(template_uc, HydroDispatch, HydroCommitmentRunOfRiver)
    template_ed = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetworkModel))
    set_device_model!(template_ed, ThermalStandard, ThermalBasicDispatch)
    set_device_model!(template_ed, PowerLoad, StaticPowerLoad)
    set_device_model!(template_ed, HydroDispatch, HydroDispatchRunOfRiver)
    feedforwards = Dict(
        "ED" => [
            SemiContinuousFeedforward(;
                component_type = T,
                source = OnVariable,
                affected_values = [ActivePowerVariable],
            ) for T in (ThermalStandard, HydroDispatch)
        ],
    )
    sim = _run_uc_ed_simulation(
        template_uc,
        sys_uc,
        template_ed,
        sys_ed,
        "hydro_status_sim";
        feedforwards = feedforwards,
    )
    container = _model_container(sim, :ED)
    @test !isempty(
        IOM.get_constraint(
            container,
            IOM.ConstraintKey(RampConstraint, HydroDispatch, "up"),
        ),
    )

    status = read_realized_variable(
        _model_results(sim, "UC", sys_uc),
        "OnVariable__HydroDispatch",
    )[
        !,
        "value",
    ]
    power = read_realized_variable(
        _model_results(sim, "ED", sys_ed),
        "ActivePowerVariable__HydroDispatch",
    )[
        !,
        "value",
    ]
    @test length(status) == length(power) == 48
    @test 0 < sum(status) < length(status)
    for (on, p) in zip(status, power)
        if on > 0.5
            @test p >= 180.0 - 1e-4
        else
            @test isapprox(p, 0.0; atol = 1e-6)
        end
    end
    # The last ED execution read the state written by the execution before it.
    status_ic =
        only(IOM.get_initial_condition(container, POM.DeviceStatus(), HydroDispatch))
    @test isapprox(IOM.get_condition(status_ic), status[47]; atol = 1e-6)
    power_ic = only(IOM.get_initial_condition(container, POM.DevicePower(), HydroDispatch))
    @test isapprox(
        IOM.get_condition(power_ic),
        power[47] / PSY.get_base_power(sys_ed);
        atol = 1e-6,
    )
end
