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

_written(n) = fill(IS.PartStatus.WRITTEN, n)

@testset "A run writes its outputs file with bundles and the emulator's own keys" begin
    dir = mktempdir()
    sim = _uc_ed_em_simulation(dir)
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    @test execute!(sim) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    out = get_outputs_folder(sim)
    @test out == joinpath(dir, "uc_ed_em", "outputs")
    doc = IS.read_outputs_document(joinpath(out, "outputs.json"))
    @test IS.get_status(doc) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    systems = [IOM.get_system(PSI.get_simulation_model(sim, n)) for n in (:UC, :ED, :EM)]
    uuids = unique(string.(PSY.get_system_uuid.(systems)))
    @test sort(collect(keys(IS.get_systems(doc)))) == sort(uuids)
    for uuid in uuids
        bundle = joinpath(out, IS.system_bundle_dirname(uuid))
        @test isfile(joinpath(bundle, "system.json"))
        @test !isfile(joinpath(bundle, "time_series.h5"))
    end
    s = PA.load_simulation_outputs(out)
    @test PA.list_model_names(s) == ["UC", "ED", "EM"]
    uc = PA.get_model_outputs(s, "UC")
    em = PA.get_model_outputs(s, "EM")
    @test PSY.get_system_uuid(IS.get_source_data(uc)) == PSY.get_system_uuid(systems[1])
    @test "OnVariable__ThermalStandard" in PA.list_dataset_names(uc, PA.VariableName)
    @test !("OnVariable__ThermalStandard" in PA.list_dataset_names(em, PA.VariableName))
    @test "ActivePowerVariable__ThermalStandard" in
          PA.list_dataset_names(em, PA.VariableName)
    @test nrow(PA.read_output_table(uc, "optimizer_stats")) == 2
    @test nrow(PA.read_output_table(PA.get_model_outputs(s, "ED"), "optimizer_stats")) == 24
    @test PA.read_output_table(em, "optimizer_stats").execution == collect(1:24)
end

function _test_same_frame(new_df, old_df)
    columns = setdiff(names(new_df), ["DateTime"])
    @test issubset(columns, names(old_df))
    @test new_df.DateTime == old_df.DateTime
    @test isapprox(
        Matrix{Float64}(new_df[!, columns]),
        Matrix{Float64}(old_df[!, columns]);
        atol = 1e-9,
    )
end

@testset "The outputs file matches the store" begin
    sim = _uc_ed_em_simulation(mktempdir())
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    @test execute!(sim) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    s = PA.load_simulation_outputs(get_outputs_folder(sim))
    store = SimulationResults(sim)
    readers = (
        (PA.VariableName, read_variable), (PA.AuxVariableName, read_aux_variable),
        (PA.ParameterName, read_parameter), (PA.ExpressionName, read_expression),
        (PA.DualName, read_dual),
    )
    for name in ("UC", "ED"), (T, read_store) in readers
        o = PA.get_model_outputs(s, name)
        old = get_decision_problem_results(store, name)
        for dataset in PA.list_dataset_names(o, T)
            new_frames = PA.read_executions(o, T(dataset); table_format = TableFormat.WIDE)
            old_frames = read_store(old, dataset; table_format = TableFormat.WIDE)
            @test collect(keys(new_frames)) == collect(keys(old_frames))
            for (t, new_df) in new_frames
                _test_same_frame(new_df, old_frames[t])
            end
        end
        @test isapprox(
            PA.read_output_table(o, "optimizer_stats").objective_value,
            read_optimizer_stats(old).objective_value,
        )
    end
    em_new = PA.get_model_outputs(s, "EM")
    em_old = get_emulation_problem_results(store)
    for (T, read_store) in (
        (PA.VariableName, read_realized_variable),
        (PA.ParameterName, read_realized_parameter),
    )
        for dataset in PA.list_dataset_names(em_new, T)
            _test_same_frame(
                PA.read_realized(em_new, T(dataset); table_format = TableFormat.WIDE),
                read_store(em_old, dataset; table_format = TableFormat.WIDE),
            )
        end
    end
end

# Window 1 of every load forecast is multiplied by `factor`; window 2 keeps its values.
function _scale_first_load_window!(sys, factor)
    name = "max_active_power"
    for load in get_components(PowerLoad, sys)
        ts = get_time_series(Deterministic, load, name)
        data = DataStructures.SortedDict(get_data(ts))
        first_window = first(keys(data))
        data[first_window] = factor .* data[first_window]
        remove_time_series!(sys, Deterministic, load, name)
        add_time_series!(
            sys,
            load,
            Deterministic(;
                name = name,
                data = data,
                resolution = PSY.get_resolution(ts),
                units = IS.get_units(ts),
                quantity_kind = IS.get_quantity_kind(ts),
                per_unit_of = IS.get_per_unit_of(ts),
            ),
        )
    end
    return
end

@testset "A solve that fails under allow_fails is skipped and the run finishes" begin
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5"))
    _scale_first_load_window!(sys, 100.0)
    sim = _ed_simulation(mktempdir(); sys = sys, allow_fails = true)
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    @test execute!(sim) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    out = get_outputs_folder(sim)
    reader = IS.open_outputs_reader(out)
    entry = only(IS.get_models(IS.get_document(reader)))
    for d in IS.get_datasets(entry)
        @test IS.read_part_status(reader, "ED", IS.get_name(d)) ==
              [IS.PartStatus.SKIPPED, IS.PartStatus.WRITTEN]
    end
    @test IS.read_table_status(reader, "ED", "optimizer_stats") == _written(2)
    o = PA.get_model_outputs(PA.load_simulation_outputs(out), "ED")
    stats = PA.read_output_table(o, "optimizer_stats")
    @test stats.execution == [1, 2]
    @test stats.termination_status[1] in (2, 6)
    @test stats.termination_status[2] == 1
    power = PA.read_executions(
        o,
        PA.VariableName(ActivePowerVariable, ThermalStandard);
        table_format = TableFormat.WIDE,
    )
    @test all(ismissing, Matrix(power[DateTime("2024-01-01T00:00:00")][!, Not(:DateTime)]))
    @test !any(ismissing, Matrix(power[DateTime("2024-01-02T00:00:00")][!, Not(:DateTime)]))
    log = read(joinpath(PSI.get_simulation_dir(sim), "logs", "simulation.log"), String)
    @test occursin("Failure Allowed", log)
end

# Four 12-hour windows of `c_sys5_events`, with every load multiplied by 100 in
# `failing_hours`, so the solves of those windows have no solution.
function _failing_hours_system(failing_hours)
    sys = deepcopy(PSB.build_system(PSITestSystems, "c_sys5_events"))
    name = "max_active_power"
    for load in collect(get_components(PowerLoad, sys))
        ts = get_time_series(SingleTimeSeries, load, name)
        data = get_data(ts)
        load_values = copy(TimeSeries.values(data))
        load_values[failing_hours] .*= 100.0
        scaled = SingleTimeSeries(
            ts,
            TimeSeries.TimeArray(TimeSeries.timestamp(data), load_values),
        )
        remove_time_series!(sys, SingleTimeSeries, load, name)
        add_time_series!(sys, load, scaled)
    end
    transform_single_time_series!(sys, Hour(12), Hour(12))
    return sys
end

function _allow_fails_model(name, template, failing_hours)
    return DecisionModel(
        template,
        _failing_hours_system(failing_hours);
        name = name,
        optimizer = HiGHS_optimizer,
        initialize_model = false,
        allow_fails = true,
    )
end

function _test_run_with_failures(models, expected_statuses)
    simulation_models = SimulationModels(models)
    sim = Simulation(;
        name = "allow_fails",
        steps = 4,
        models = simulation_models,
        sequence = SimulationSequence(;
            models = simulation_models,
            ini_cond_chronology = InterProblemChronology(),
        ),
        simulation_folder = mktempdir(),
    )
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    @test execute!(sim) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    reader = IS.open_outputs_reader(get_outputs_folder(sim))
    entries = IS.get_models(IS.get_document(reader))
    @test length(entries) == length(expected_statuses)
    for entry in entries, d in IS.get_datasets(entry)
        name = IS.get_name(entry)
        @test IS.read_part_status(reader, name, IS.get_name(d)) == expected_statuses[name]
    end
    return
end

const _NO_HOURS = 1:0
const _FIRST_SKIPPED =
    [
        IS.PartStatus.SKIPPED,
        IS.PartStatus.WRITTEN,
        IS.PartStatus.WRITTEN,
        IS.PartStatus.WRITTEN,
    ]
const _SECOND_SKIPPED =
    [
        IS.PartStatus.WRITTEN,
        IS.PartStatus.SKIPPED,
        IS.PartStatus.WRITTEN,
        IS.PartStatus.WRITTEN,
    ]

@testset "A unit commitment run continues after a failed middle solve" begin
    uc = _allow_fails_model("UC", get_template_basic_uc_simulation(), 13:24)
    @test IOM.warm_start_enabled(uc)
    _test_run_with_failures([uc], Dict("UC" => _SECOND_SKIPPED))
end

@testset "A unit commitment run continues after a failed first solve" begin
    uc = _allow_fails_model("UC", get_template_basic_uc_simulation(), 1:12)
    _test_run_with_failures([uc], Dict("UC" => _FIRST_SKIPPED))
end

# The system state takes values only when the last model of the sequence solves, and then
# holds none for a model that failed. The unit commitment cannot read either state.
@testset "A failed first solve of one model leaves the other model running" begin
    for (uc_hours, ed_hours, uc_statuses, ed_statuses) in (
        (1:12, _NO_HOURS, _FIRST_SKIPPED, _written(4)),
        (_NO_HOURS, 1:12, _written(4), _FIRST_SKIPPED),
    )
        models = [
            _allow_fails_model("UC", get_template_basic_uc_simulation(), uc_hours),
            _allow_fails_model("ED", get_template_nomin_ed_simulation(), ed_hours),
        ]
        _test_run_with_failures(models, Dict("UC" => uc_statuses, "ED" => ed_statuses))
    end
end

@testset "A failed write aborts the run and keeps what was flushed" begin
    sim = _ed_simulation(mktempdir())
    @test build!(sim; console_level = Logging.Error) == PSI.SimulationBuildStatus.BUILT
    ed = PSI.get_simulation_model(sim, :ED)
    PSI._outputs_descriptions(sim)[:ED] = IOM.describe_model_outputs(ed, 1)
    @test execute!(sim) == PSI.RunStatus.FAILED
    out = get_outputs_folder(sim)
    doc = IS.read_outputs_document(joinpath(out, "outputs.json"))
    @test IS.get_status(doc) == PSI.RunStatus.FAILED
    reader = IS.open_outputs_reader(out)
    for d in IS.get_datasets(only(IS.get_models(IS.get_document(reader))))
        @test IS.read_part_status(reader, "ED", IS.get_name(d)) == _written(1)
    end
    uuid = string(PSY.get_system_uuid(IOM.get_system(ed)))
    @test isfile(joinpath(out, IS.system_bundle_dirname(uuid), "system.json"))
    o = PA.get_model_outputs(PA.load_simulation_outputs(out; ignore_status = true), "ED")
    @test PA.execution_timestamps(o) == [DateTime("2024-01-01T00:00:00")]
end
