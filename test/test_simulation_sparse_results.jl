# A result held in a `SparseAxisArray` container, such as the reserve provision of the
# stepwise-cost (ORDC) reserves, reaches the stores and the exports as a dense array with one
# row per time step.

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

_sparse_reserve_names(results) =
    filter(n -> startswith(n, "ActivePowerReserveVariable"), list_variable_names(results))

@testset "Sparse reserve results read back with one row per step (in memory: $(in_memory))" for in_memory in
                                                                                                (
    true,
    false,
)
    sys = _ordc_reserve_system()
    horizon = PSY.get_forecast_horizon(sys) ÷ PSY.get_time_series_resolutions(sys)[1]
    sim = _ordc_simulation(sys)
    @test execute!(sim; in_memory = in_memory) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    results = get_decision_problem_results(SimulationResults(sim), "UC")
    names = _sparse_reserve_names(results)
    @test !isempty(names)
    for name in names, df in values(read_variable(results, name))
        @test length(unique(df.DateTime)) == horizon
        @test !any(isnan, df.value)
    end
end

@testset "Exported sparse reserve results have one row per step" begin
    sys = _ordc_reserve_system()
    horizon = PSY.get_forecast_horizon(sys) ÷ PSY.get_time_series_resolutions(sys)[1]
    sim = _ordc_simulation(sys)
    exports = [OptimizationProblemOutputsExport("UC"; store_all_variables = true)]
    @test execute!(sim; exports = exports) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    variables_dir = joinpath(PSI.get_results_dir(sim), "UC", "variables")
    files = filter(f -> startswith(f, "ActivePowerReserveVariable"), readdir(variables_dir))
    @test !isempty(files)
    for file in files
        df = CSV.read(joinpath(variables_dir, file), DataFrames.DataFrame)
        @test DataFrames.nrow(df) == horizon
        @test issorted(df.DateTime) && allunique(df.DateTime)
    end
end
