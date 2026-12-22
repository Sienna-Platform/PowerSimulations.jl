@testset "Test partitions and step ranges" begin
    partitions = SimulationPartitions(2, 1, 0)
    @test PSI.get_absolute_step_range(partitions, 1) == 1:1
    @test PSI.get_valid_step_offset(partitions, 1) == 1
    @test PSI.get_valid_step_length(partitions, 1) == 1
    @test PSI.get_absolute_step_range(partitions, 2) == 2:2
    @test PSI.get_valid_step_offset(partitions, 2) == 1
    @test PSI.get_valid_step_length(partitions, 2) == 1

    partitions = SimulationPartitions(365, 7, 1)
    @test get_num_partitions(partitions) == 53
    @test PSI.get_absolute_step_range(partitions, 1) == 1:7
    @test PSI.get_valid_step_offset(partitions, 1) == 1
    @test PSI.get_valid_step_length(partitions, 1) == 7
    @test PSI.get_absolute_step_range(partitions, 2) == 7:14
    @test PSI.get_valid_step_offset(partitions, 2) == 2
    @test PSI.get_valid_step_length(partitions, 2) == 7
    @test PSI.get_absolute_step_range(partitions, 52) == 357:364
    @test PSI.get_valid_step_offset(partitions, 52) == 2
    @test PSI.get_valid_step_length(partitions, 52) == 7
    @test PSI.get_absolute_step_range(partitions, 53) == 364:365
    @test PSI.get_valid_step_offset(partitions, 53) == 2
    @test PSI.get_valid_step_length(partitions, 53) == 1

    @test_throws ErrorException PSI.get_absolute_step_range(partitions, -1)
    @test_throws ErrorException PSI.get_absolute_step_range(partitions, 54)
end

@testset "Test interrupt detection" begin
    remote = PSI.Distributed.RemoteException(
        1,
        CapturedException(InterruptException(), Any[]),
    )
    @test PSI._is_interrupt(InterruptException())
    @test PSI._is_interrupt(remote)
    interrupt_task = @async throw(InterruptException())
    try
        wait(interrupt_task)
    catch
    end
    failed_task = @async error("failed")
    try
        wait(failed_task)
    catch
    end
    @test PSI._is_interrupt(TaskFailedException(interrupt_task))
    @test !PSI._is_interrupt(TaskFailedException(failed_task))
    @test PSI._is_interrupt(CompositeException([ErrorException("failed"), remote]))
    @test !PSI._is_interrupt(ErrorException("failed"))
    @test !PSI._is_interrupt(
        CompositeException([
            PSI.Distributed.RemoteException(
                1,
                CapturedException(ErrorException("failed"), Any[]),
            ),
        ]),
    )
end

@testset "Partition ranges follow the valid steps" begin
    results =
        PSI.SimulationPartitionResults("unused", "sim", SimulationPartitions(365, 7, 1))
    @test PSI._partition_ranges(results, 1, 365 * 24) == (1:168, 1)
    @test PSI._partition_ranges(results, 2, 365 * 24) == (25:192, 169)
    @test PSI._partition_ranges(results, 53, 365 * 24) == (25:48, 8737)
end

include(joinpath(BASE_DIR, "test", "run_partitioned_simulation.jl"))

_outputs_status(outputs_dir) =
    IS.get_status(IS.read_outputs_document(joinpath(outputs_dir, "outputs.json")))

@testset "Join of a partitioned simulation" begin
    dir = mktempdir()
    run_cli(args...) = PSI.process_simulation_partition_cli_args(
        build_simulation,
        execute_simulation,
        args...,
    )
    run_cli(
        "setup",
        "--simulation-name=partitioned",
        "--num-steps=3",
        "--num-period-steps=1",
        "--num-overlap-steps=1",
        "--output-dir=$dir",
    )
    for i in 1:3
        run_cli(
            "execute",
            "--simulation-name=partitioned",
            "--index=$i",
            "--output-dir=$dir",
        )
    end

    base = joinpath(dir, "partitioned")
    main = get_outputs_folder(dir, "partitioned")
    part(i) = PSI._partition_outputs_folder(PSI.SimulationPartitionResults(base), i)
    main_status() = _outputs_status(main)
    snapshot = joinpath(dir, "main-snapshot")
    cp(main, snapshot)
    function restore_main()
        rm(main; recursive = true)
        cp(snapshot, main)
        return
    end
    aside(file) = file * ".aside"

    @testset "Setup leaves the main file RUNNING with its bundles" begin
        @test main_status() == PSI.RunStatus.RUNNING
        doc = IS.read_outputs_document(joinpath(main, "outputs.json"))
        @test all(isdir(joinpath(main, d)) for d in values(IS.get_systems(doc)))
        # Both PTDF models declare `network_factors`. The join below finalizes the file only
        # when setup wrote them, since finalize! requires every declared attachment.
        @test all(!isempty(IS.get_attachments(m)) for m in IS.get_models(doc))
    end

    @testset "A partition with other contents than the main file is refused" begin
        read_main() = IS.read_outputs_document(joinpath(main, "outputs.json"))
        @test isnothing(PSI._check_partition_contents(read_main(), read_main(), 2))

        no_model = read_main()
        removed_model = IS.get_name(pop!(IS.get_models(no_model)))
        no_dataset = read_main()
        removed_dataset =
            IS.get_name(pop!(IS.get_datasets(first(IS.get_models(no_dataset)))))
        no_table = read_main()
        removed_table = IS.get_name(pop!(IS.get_tables(first(IS.get_models(no_table)))))
        for (partition, removed) in (
            (no_model, removed_model),
            (no_dataset, removed_dataset),
            (no_table, removed_table),
        )
            for (merged, source) in ((read_main(), partition), (partition, read_main()))
                e = try
                    PSI._check_partition_contents(merged, source, 2)
                catch e
                    e
                end
                @test e isa ErrorException
                @test occursin("index = 2", e.msg)
                @test occursin(removed, e.msg)
            end
        end
    end

    @testset "A join copies each partition's valid steps" begin
        @test PSI.join_simulation(base) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
        @test main_status() == PSI.RunStatus.SUCCESSFULLY_FINALIZED
        merged_outputs = PA.load_simulation_outputs(main)
        for i in 1:3
            source_outputs = PA.load_simulation_outputs(part(i))
            step_start = DateTime("2024-01-01T00:00:00") + Day(i - 1)
            for (name, per_step) in (("UC", 1), ("ED", 24))
                merged = PA.get_model_outputs(merged_outputs, name)
                source = PA.get_model_outputs(source_outputs, name)
                for dataset in PA.list_dataset_names(merged, PA.VariableName)
                    key = PA.VariableName(dataset)
                    m = PA.read_executions(merged, key; table_format = TableFormat.WIDE)
                    p = PA.read_executions(source, key; table_format = TableFormat.WIDE)
                    starts =
                        filter(t -> step_start <= t < step_start + Day(1), collect(keys(m)))
                    @test length(starts) == per_step
                    for t in starts
                        @test isequal(m[t], p[t])
                    end
                end
            end
        end
    end

    @testset "A refused join leaves the main file RUNNING, then a join with skip_failures ends FAILED" begin
        restore_main()
        document = joinpath(part(2), "outputs.json")
        mv(document, aside(document))
        h5 = joinpath(main, "outputs.h5")
        before = mtime(h5)
        @test_throws ErrorException PSI.join_simulation(base)
        @test main_status() == PSI.RunStatus.RUNNING
        @test mtime(h5) == before
        @test PSI.join_simulation(base; skip_failures = true) == PSI.RunStatus.FAILED
        @test main_status() == PSI.RunStatus.FAILED
        reader = IS.open_outputs_reader(main)
        written, skipped = IS.PartStatus.WRITTEN, IS.PartStatus.SKIPPED
        for (name, per_step) in (("UC", 1), ("ED", 24)),
            dataset in IS.get_datasets(IS.get_model(reader, name))

            @test IS.read_part_status(reader, name, IS.get_name(dataset)) == vcat(
                fill(written, per_step),
                fill(skipped, per_step),
                fill(written, per_step),
            )
        end
    end

    @testset "The join command fails on failed partitions, with or without --skip-failures" begin
        restore_main()
        cli_args = ("join", "--simulation-name=partitioned", "--output-dir=$dir")
        @test_throws ErrorException run_cli(cli_args...)
        @test main_status() == PSI.RunStatus.RUNNING
        # The command must fail even with --skip-failures so that scripts detect the failure,
        # but only after merging the results of the successful jobs.
        @test_throws ErrorException run_cli(cli_args..., "--skip-failures")
        @test main_status() == PSI.RunStatus.FAILED

        # Options must be rejected if they have an invalid value or are missing a required
        # value.
        for invalid_option in ("--skip-failures=maybe", "--simulation-name")
            @test_throws ErrorException PSI.process_simulation_partition_cli_args(
                build_simulation,
                execute_simulation,
                cli_args...,
                invalid_option,
            )
        end

        # Option values may contain '=': only the first '=' separates the name from the
        # value. The parse succeeds and the failure comes from the nonexistent simulation
        # named "a=b", not from option parsing.
        parse_err = try
            PSI.process_simulation_partition_cli_args(
                build_simulation,
                execute_simulation,
                "join",
                "--simulation-name=a=b",
                "--output-dir=$dir",
            )
            nothing
        catch e
            e
        end
        @test parse_err !== nothing
        @test !occursin("Invalid option", sprint(showerror, parse_err))
    end

    @testset "A partition file that cannot be opened is skipped only with skip_failures" begin
        document = joinpath(part(2), "outputs.json")
        mv(aside(document), document)
        restore_main()
        h5 = joinpath(part(3), "outputs.h5")
        mv(h5, aside(h5))
        @test_throws ArgumentError PSI.join_simulation(base)
        @test main_status() == PSI.RunStatus.FAILED
        restore_main()
        @test PSI.join_simulation(base; skip_failures = true) == PSI.RunStatus.FAILED
        @test main_status() == PSI.RunStatus.FAILED
        mv(aside(h5), h5)
    end

    @testset "An unreadable partition status propagates" begin
        restore_main()
        document = joinpath(part(3), "outputs.json")
        mv(document, aside(document))
        write(document, "not JSON")
        @test_throws Exception PSI.join_simulation(base)
        @test_throws Exception PSI.join_simulation(base; skip_failures = true)
        @test main_status() == PSI.RunStatus.RUNNING
        mv(aside(document), document; force = true)
        @test PSI.join_simulation(base) == PSI.RunStatus.SUCCESSFULLY_FINALIZED
    end
end

@testset "A parallel run joins into one file matching a regular run" begin
    sim_dir = mktempdir()
    partition_name = "partitioned"
    run_parallel_simulation(
        build_simulation,
        execute_simulation;
        script = joinpath(BASE_DIR, "test", "run_partitioned_simulation.jl"),
        output_dir = sim_dir,
        name = partition_name,
        num_steps = 3,
        period = 1,
        num_overlap_steps = 1,
        # Running multiple processes in CI can kill the VM.
        num_parallel_processes = haskey(ENV, "CI") ? 1 : 3,
        exeflags = "--project=test",
        force = true,
    )
    partitioned_folder = get_outputs_folder(sim_dir, partition_name)
    @test _outputs_status(partitioned_folder) == PSI.RunStatus.SUCCESSFULLY_FINALIZED

    regular_name = "regular"
    regular_sim = build_simulation(
        sim_dir,
        regular_name;
        initial_time = DateTime("2024-01-02T00:00:00"),
        num_steps = 1,
        HiGHS_optimizer = HiGHS_optimizer,
    )
    @test execute_simulation(regular_sim) == PSI.RunStatus.SUCCESSFULLY_FINALIZED

    regular_outputs = PA.load_simulation_outputs(get_outputs_folder(sim_dir, regular_name))
    partitioned_outputs = PA.load_simulation_outputs(partitioned_folder)
    # The realized values of the regular run's only step keep the full horizon, so compare
    # the day that both runs realize.
    function read_day(outputs, key)
        df = PA.read_realized(outputs, key; table_format = TableFormat.WIDE)
        day_start = DateTime("2024-01-02T00:00:00")
        return df[day_start .<= df.DateTime .< day_start + Day(1), :]
    end

    key_strings_to_skip = ("Flow", "On", "Off", "Shut", "Start", "Stop")
    for name in ("ED", "UC"),
        T in (PA.VariableName, PA.AuxVariableName, PA.ParameterName, PA.ExpressionName)

        regular = PA.get_model_outputs(regular_outputs, name)
        partitioned = PA.get_model_outputs(partitioned_outputs, name)
        datasets = PA.list_dataset_names(regular, T)
        @test datasets == PA.list_dataset_names(partitioned, T)
        for dataset in datasets
            rdf = read_day(regular, T(dataset))
            pdf = read_day(partitioned, T(dataset))
            @test nrow(rdf) > 0
            @test rdf.DateTime == pdf.DateTime
            @test names(rdf) == names(pdf)
            any(s -> occursin(s, dataset), key_strings_to_skip) && continue
            if occursin("ProductionCostExpression", dataset) ||
               occursin("FuelCostExpression__ThermalStandard", dataset)
                atol = 11000
            else
                atol = 1e-6
            end
            r_sum = sum(sum, eachcol(rdf[!, 2:end]); init = 0.0)
            p_sum = sum(sum, eachcol(pdf[!, 2:end]); init = 0.0)
            if !isapprox(r_sum, p_sum; atol = atol)
                @error "Mismatch" r_sum p_sum dataset
            end
            @test isapprox(r_sum, p_sum; atol = atol)
        end
    end
end
