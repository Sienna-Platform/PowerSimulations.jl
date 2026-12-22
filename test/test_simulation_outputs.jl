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

function _uc_ed_em_simulation(
    dir;
    name = "uc_ed_em",
    steps = 2,
    compress_outputs = false,
)
    sys_uc = PSB.build_system(PSITestSystems, "c_sys5_events")
    transform_single_time_series!(sys_uc, Hour(24), Hour(12))
    sys_ed = PSB.build_system(PSITestSystems, "c_sys5_events")
    transform_single_time_series!(sys_ed, Hour(3), Hour(1))
    sys_em = PSB.build_system(PSITestSystems, "c_sys5_events")
    template_uc = get_template_basic_uc_simulation()
    template_ed = get_template_nomin_ed_simulation()
    template_em = get_template_nomin_ed_simulation()
    for template in (template_uc, template_ed, template_em)
        set_device_model!(template, Line, StaticBranch)
    end
    models = SimulationModels(;
        decision_models = [
            DecisionModel(
                template_uc,
                sys_uc;
                name = "UC",
                initialize_model = false,
                optimizer = HiGHS_optimizer,
            ),
            DecisionModel(
                template_ed,
                sys_ed;
                name = "ED",
                initialize_model = false,
                optimizer = HiGHS_optimizer,
            ),
        ],
        emulation_model = EmulationModel(
            template_em,
            sys_em;
            name = "EM",
            optimizer = HiGHS_optimizer,
        ),
    )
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
        compress_outputs = compress_outputs,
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

@testset "Build describes every model of the run" begin
    sim = _uc_ed_em_simulation(mktempdir())
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    doc = PSI._outputs_document(sim)
    @test IS.get_kind(doc) == "simulation"
    @test IS.get_name.(IS.get_models(doc)) == ["UC", "ED", "EM"]
    params = IS.get_simulation(doc)
    @test params.execution_order == ["UC", "ED", "EM"]
    @test params.num_steps == 2
    @test params.step_resolution == Dates.Millisecond(Hour(12))
    @test params.initial_time == DateTime("2024-01-01T00:00:00")
    producer = IS.get_producer(doc)
    @test IS.get_package(producer) == "PowerSimulations"
    @test IS.get_version(producer) == string(pkgversion(PowerSimulations))
    @test IS.get_runtime(producer) == "julia $(VERSION)"
    @test PSI._run_axis_length.(IS.get_models(doc)) == [2, 24, 24]
    @test all(
        isempty(IS.get_filters(d)) for m in IS.get_models(doc) for d in IS.get_datasets(m)
    )
    @test length(doc.systems) == 3
    @test Set(first.(keys(PSI._outputs_axis_data(sim)))) == Set(["UC", "ED", "EM"])
end

@testset "compress_outputs = true gives every dataset the filters" begin
    sim = _uc_ed_em_simulation(mktempdir(); compress_outputs = true)
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    doc = PSI._outputs_document(sim)
    @test all(
        IS.get_filters(d) == ["shuffle", "deflate:3"] for m in IS.get_models(doc) for
        d in IS.get_datasets(m)
    )
end

@testset "Models that share a System list it once" begin
    sys = PSB.build_system(PSITestSystems, "c_sys5_uc")
    models = SimulationModels([
        DecisionModel(
            get_template_nomin_ed_simulation(),
            sys;
            name = name,
            optimizer = HiGHS_optimizer,
        ) for name in ("A", "B")
    ])
    sim = Simulation(;
        name = "shared",
        steps = 1,
        models = models,
        sequence = SimulationSequence(; models = models),
        simulation_folder = mktempdir(),
    )
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    uuid = string(PSY.get_system_uuid(sys))
    @test PSI._outputs_document(sim).systems == Dict(uuid => "system-$uuid")
    @test only(values(PSI._distinct_systems(sim))) === sys
end

@testset "A model without a run axis has no run axis length" begin
    model = IS.OutputsModel(;
        name = "no_axes",
        model_type = "DecisionModel",
        source_data_uuid = "",
        supports_realized_values_post_calculation = false,
        settings = Dict{String, Any}(),
        axes = IS.OutputAxis[],
        datasets = IS.OutputDataset[],
    )
    @test_throws r"no_axes" PSI._run_axis_length(model)
end
