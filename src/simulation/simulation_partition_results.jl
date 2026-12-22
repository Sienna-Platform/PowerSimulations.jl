# Failure-handling contract for partitioned simulations (run_parallel_simulation and
# join_simulation). The status of a run is the status in its outputs.json:
#
# 1. Setup leaves the main outputs file RUNNING, and only a join that merges finalizes it:
#    SUCCESSFULLY_FINALIZED when every partition was merged, FAILED otherwise. A failed
#    run_parallel_simulation and a join that refuses failed partitions leave it RUNNING, so
#    that a later join with skip_failures = true can still merge the successful partitions.
# 2. The exception that caused a failure always reaches the caller. An exception during the
#    merge, an interrupt included, marks the main file FAILED, because the merge may have
#    partially completed.
# 3. A missing partition outputs.json means that the partition job died. Any other error
#    while reading a partition's status (a missing run folder, permissions, parse errors)
#    indicates a problem with this process or environment and propagates instead of being
#    reclassified as a partition failure.
# 4. With skip_failures = true, a partition whose outputs cannot be opened is skipped. An
#    error found while copying an opened partition propagates, and so does
#    InterruptException.
# 5. The models, datasets and tables of a partition must exactly match those of the main
#    file; a mismatch in either direction is an error.
# 6. The steps of a partition that is not merged are marked SKIPPED, and the other
#    partitions keep their own steps.

"""
Handles merging of simulation partitions
"""
struct SimulationPartitionResults
    "Directory of main simulation"
    path::String
    "User-defined simulation name"
    simulation_name::String
    "Defines how the simulation is split into partitions"
    partitions::SimulationPartitions
end

function SimulationPartitionResults(path::AbstractString)
    config_file = joinpath(path, "simulation_partitions", "config.json")
    config = open(config_file, "r") do io
        JSON.parse(io; dicttype = Dict{String, Any})
    end
    partitions = IS.deserialize(SimulationPartitions, config)
    return SimulationPartitionResults(path, basename(path), partitions)
end

"""
Merge the outputs of all partitions into the main outputs file and return its final status.

Throw an exception if any partition job failed, unless `skip_failures` is `true`. The main
outputs file then stays `RUNNING`. A join that merges finalizes it, so it can merge once.

# Arguments

  - `path::AbstractString`: Directory of the main simulation.
  - `skip_failures::Bool`: If `true`, log and skip the partitions whose job failed or whose
    outputs cannot be opened, and merge the outputs of the others. The main outputs file
    ends `RunStatus.FAILED` whenever any partition was not merged.
"""
function join_simulation(path::AbstractString; skip_failures = false)
    results = SimulationPartitionResults(path)
    return join_simulation(results; skip_failures = skip_failures)
end

function join_simulation(results::SimulationPartitionResults; skip_failures = false)
    failed_partitions = _check_jobs(results)
    if !isempty(failed_partitions) && !skip_failures
        error(
            "These partition jobs were not successful: $failed_partitions. " *
            "Refer to the log messages above for the affected simulation steps. " *
            "The main outputs file stays RUNNING. Pass skip_failures = true " *
            "(--skip-failures on the command line) to skip the failed jobs and merge the " *
            "outputs of the successful jobs.",
        )
    end

    main_dir = joinpath(results.path, OUTPUTS_DIR)
    main = IS.read_outputs_document(_outputs_document_path(main_dir))
    w = IS.reopen_outputs_writer(main_dir)
    try
        not_merged =
            _merge_partitions!(w, results, main, Set(failed_partitions), skip_failures)
        if isempty(not_merged)
            status = RunStatus.SUCCESSFULLY_FINALIZED
        else
            status = RunStatus.FAILED
        end
        IS.finalize!(w; status = status)
        return status
    catch
        IS.abort!(w)
        rethrow()
    end
end

_outputs_document_path(outputs_dir::AbstractString) = joinpath(outputs_dir, "outputs.json")

function _partition_outputs_folder(results::SimulationPartitionResults, index::Int)
    partition_path = joinpath(results.path, "simulation_partitions", string(index))
    return get_outputs_folder(partition_path, results.simulation_name)
end

"""
Return the absolute range of simulation steps that the partition with the given index
contributes to the main outputs file (excludes overlap steps).
"""
function _valid_step_range(x::SimulationPartitionResults, index::Int)
    step_range = get_absolute_step_range(x.partitions, index)
    first_step = step_range[get_valid_step_offset(x.partitions, index)]
    return first_step:(first_step + get_valid_step_length(x.partitions, index) - 1)
end

"""
Return the positions of the valid steps of a partition on the run axis of its own outputs,
and the position in the main file where they start. `run_length` is the length of the run axis
in the main file.
"""
function _partition_ranges(
    results::SimulationPartitionResults,
    index::Int,
    run_length::Int,
)
    num_steps = results.partitions.num_steps
    IS.@assert_op run_length % num_steps == 0
    per_step = run_length ÷ num_steps
    step_range = get_absolute_step_range(results.partitions, index)
    valid_range = _valid_step_range(results, index)
    source_start = 1 + per_step * (first(valid_range) - first(step_range))
    source_positions = range(source_start; length = length(valid_range) * per_step)
    return source_positions, (first(valid_range) - 1) * per_step + 1
end

"""
Return the indexes of the partition jobs that were not successful. Log an error message
for each one of them.
"""
function _check_jobs(results::SimulationPartitionResults)
    failed_jobs = Int[]
    for i in 1:get_num_partitions(results.partitions)
        document_path = _outputs_document_path(_partition_outputs_folder(results, i))
        if isfile(document_path)
            status = IS.get_status(IS.read_outputs_document(document_path))
        else
            @error "Partition job index = $i has no $document_path; it may have died " *
                   "before running."
            status = RunStatus.FAILED
        end
        if status != RunStatus.SUCCESSFULLY_FINALIZED
            @error "Partition job index = $i was not successful: status = $status. " *
                   "It cannot provide the outputs for steps = $(_valid_step_range(results, i))."
            push!(failed_jobs, i)
        end
    end

    return failed_jobs
end

"""
Copy the valid steps of every partition into the main outputs file and return the indexes of
the partitions that were not merged, whose steps are marked skipped.

Partitions in `skip` are never merged. If `skip_failures` is `true`, partitions whose outputs
cannot be opened are not merged either; otherwise, propagate the exception.
"""
function _merge_partitions!(
    w::IS.OutputsWriter,
    results::SimulationPartitionResults,
    main::IS.OutputsDocument,
    skip::Set{Int},
    skip_failures::Bool,
)
    not_merged = Int[]
    for index in 1:get_num_partitions(results.partitions)
        if index in skip
            @warn "Skip the outputs of the failed partition job index = $index. Steps = " *
                  "$(_valid_step_range(results, index)) are marked skipped."
            _mark_partition_skipped!(w, results, main, index)
            push!(not_merged, index)
            continue
        end
        reader = try
            IS.open_outputs_reader(_partition_outputs_folder(results, index))
        catch e
            (!skip_failures || _is_interrupt(e)) && rethrow()
            @error "Failed to open the outputs of partition job index = $index. Steps = " *
                   "$(_valid_step_range(results, index)) are marked skipped." exception =
                (e, catch_backtrace())
            _mark_partition_skipped!(w, results, main, index)
            push!(not_merged, index)
            continue
        end
        _copy_partition!(w, results, main, reader, index)
    end
    return not_merged
end

function _mark_partition_skipped!(
    w::IS.OutputsWriter,
    results::SimulationPartitionResults,
    main::IS.OutputsDocument,
    index::Int,
)
    for model in IS.get_models(main)
        source_positions, destination_start =
            _partition_ranges(results, index, _run_axis_length(model))
        positions = range(destination_start; length = length(source_positions))
        IS.mark_skipped!(w, IS.get_name(model), positions)
    end
    return
end

function _copy_partition!(
    w::IS.OutputsWriter,
    results::SimulationPartitionResults,
    main::IS.OutputsDocument,
    reader::IS.OutputsReader,
    index::Int,
)
    _check_partition_contents(main, IS.get_document(reader), index)
    for model in IS.get_models(main)
        source_positions, destination_start =
            _partition_ranges(results, index, _run_axis_length(model))
        IS.copy_outputs_range!(
            w,
            reader,
            IS.get_name(model),
            source_positions,
            destination_start;
            tables = _sorted_names(IS.get_tables(model)),
        )
    end
    return
end

_sorted_names(items) = sort!(String[IS.get_name(item) for item in items])

"""
Throw an error unless the partition has the models of the main file, each with the same
datasets and tables.
"""
function _check_partition_contents(
    main::IS.OutputsDocument,
    partition::IS.OutputsDocument,
    index::Int,
)
    _check_same_names(
        _sorted_names(IS.get_models(main)),
        _sorted_names(IS.get_models(partition)),
        "models",
        index,
    )
    partition_models =
        Dict(IS.get_name(model) => model for model in IS.get_models(partition))
    for main_model in IS.get_models(main)
        name = IS.get_name(main_model)
        partition_model = partition_models[name]
        _check_same_names(
            _sorted_names(IS.get_datasets(main_model)),
            _sorted_names(IS.get_datasets(partition_model)),
            "datasets of model $name",
            index,
        )
        _check_same_names(
            _sorted_names(IS.get_tables(main_model)),
            _sorted_names(IS.get_tables(partition_model)),
            "tables of model $name",
            index,
        )
    end
    return
end

function _check_same_names(
    main_names::Vector{String},
    partition_names::Vector{String},
    label::AbstractString,
    index::Int,
)
    if main_names != partition_names
        error(
            "The $label differ between partition index = $index and the main outputs " *
            "file: partition = $partition_names, main = $main_names. The partition was " *
            "likely built with different inputs than the main simulation.",
        )
    end
    return
end
