function _ed_simulation(
    dir;
    name = "ed",
    steps = 2,
    sys = PSB.build_system(PSITestSystems, "c_sys5_uc"),
    allow_fails = false,
)
    models = SimulationModels([
        DecisionModel(
            get_template_nomin_ed_simulation(),
            sys;
            name = "ED",
            optimizer = HiGHS_optimizer,
            allow_fails = allow_fails,
        ),
    ])
    sequence = SimulationSequence(;
        models = models,
        ini_cond_chronology = InterProblemChronology(),
    )
    return Simulation(;
        name = name,
        steps = steps,
        models = models,
        sequence = sequence,
        simulation_folder = dir,
    )
end

@testset "get_outputs_folder names the latest run" begin
    dir = mktempdir()
    @test_throws ArgumentError get_outputs_folder(dir, "ed")
    mkdir(joinpath(dir, "other"))
    mkdir(joinpath(dir, "red-12"))
    @test_throws ArgumentError get_outputs_folder(dir, "ed")
    mkdir(joinpath(dir, "ed"))
    @test get_outputs_folder(dir, "ed") == joinpath(dir, "ed", "outputs")
    mkdir(joinpath(dir, "ed-2"))
    mkdir(joinpath(dir, "ed-10"))
    mkdir(joinpath(dir, "ed-x-11"))
    @test get_outputs_folder(dir, "ed") == joinpath(dir, "ed-10", "outputs")
end

@testset "Each build of a simulation gets its own run folder" begin
    dir = mktempdir()
    first_sim = _ed_simulation(dir)
    @test_throws ArgumentError get_outputs_folder(first_sim)
    @test build!(first_sim; console_level = Logging.Error) ==
          PSI.SimulationBuildStatus.BUILT
    @test get_outputs_folder(first_sim) == joinpath(dir, "ed", "outputs")
    second_sim = _ed_simulation(dir)
    @test build!(second_sim; console_level = Logging.Error) ==
          PSI.SimulationBuildStatus.BUILT
    @test get_outputs_folder(second_sim) == joinpath(dir, "ed-2", "outputs")
    @test get_outputs_folder(dir, "ed") == joinpath(dir, "ed-2", "outputs")
    @test !PSI.get_compress_outputs(second_sim)
end
