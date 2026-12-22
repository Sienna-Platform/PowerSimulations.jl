# A result held in a `SparseAxisArray` container, such as the reserve provision of the
# stepwise-cost (ORDC) reserves, reaches the outputs file as a dense array with one row per
# time step.

function _ordc_reserve_system()
    sys = PSB.build_system(PSITestSystems, "c_sys5_uc"; add_reserves = true)
    static_ordc = first(get_components(PSY.has_demand_curve, PSY.OnlineReserve, sys))
    _add_ts_ordc!(sys, "ORDC_TS1", static_ordc;
        incrs_x = (0.03, 0.13, 0.07), incrs_y = (0.03, 0.13, 0.07))
    return sys
end

function _ordc_simulation(sys)
    initial_time = first(PSY.get_forecast_initial_times(sys))
    model = DecisionModel(_ordc_template(), sys; name = "UC", store_variable_names = true,
        optimizer = HiGHS_optimizer, initial_time = initial_time)
    models = SimulationModels(; decision_models = [model])
    sequence = SimulationSequence(;
        models = models, ini_cond_chronology = InterProblemChronology())
    sim = Simulation(; name = "sparse_results", steps = 2, models = models,
        sequence = sequence, initial_time = initial_time,
        simulation_folder = mktempdir())
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    return sim
end

# Sparse reserve results read back with one row per step.
@testset "Sparse reserve results" begin
    sys = _ordc_reserve_system()
    horizon = PSY.get_forecast_horizon(sys) ÷ PSY.get_time_series_resolutions(sys)[1]
    sim = _ordc_simulation(sys)
    @test execute!(sim) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    uc = model_outputs(sim, "UC")
    reserve_names = filter(
        startswith("ActivePowerReserveVariable"),
        PA.list_dataset_names(uc, PA.VariableName),
    )
    @test !isempty(reserve_names)
    for name in reserve_names
        executions = PA.read_executions(uc, PA.VariableName(name))
        @test length(executions) == 2
        for df in values(executions)
            @test length(unique(df.DateTime)) == horizon
            @test !any(isnan, df.value)
        end
    end
end
