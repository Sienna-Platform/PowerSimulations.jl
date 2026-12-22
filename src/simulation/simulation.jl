"""
    Simulation(;
        sequence::SimulationSequence,
        name::String,
        steps::Int,
        models::SimulationModels,
        simulation_folder::AbstractString,
        initial_time = nothing,
        compress_outputs::Bool = false,
    )

Construct the `Simulation` structure to run the sequence of decision and emulation models specified.

# Arguments

  - `sequence::SimulationSequence`: Simulation sequence that specify how the decision and emulation models will be executed.
  - `name::String`: Name of the Simulation
  - `steps::Int`: Number of steps on which the sequence of models will be executed
  - `models::SimulationModels`: List of Decision and Emulation Models
  - `simulation_folder::String`: Folder on which results will be stored
  - `initial_time::Union{Nothing, Dates.DateTime} = nothing`: Initial time of which the
    simulation starts. If nothing it will default to the first timestamp of time series of the system.
  - `compress_outputs::Bool = false`: `true` writes every dataset with the `shuffle` and
    `deflate:3` filters

# Example

```julia
template_uc = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetworkModel))
set_device_model!(template_uc, ThermalStandard, ThermalBasicUnitCommitment)
template_ed = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetworkModel))
set_device_model!(template_ed, ThermalStandard, ThermalBasicDispatch)
my_decision_model_uc = DecisionModel(template_1, sys_uc, optimizer, name = "UC")
my_decision_model_ed = DecisionModel(template_ed, sys_ed, optimizer, name = "ED")
models = SimulationModels(
    decision_models = [
        my_decision_model_uc,
        my_decision_model_ed
    ]
)
# The following sequence set the commitment variables (`OnVariable`) for `ThermalStandard` units from UC to ED.
sequence = SimulationSequence(;
    models = models,
    feedforwards = Dict(
        "ED" => [
            SemiContinuousFeedforward(;
                component_type = ThermalStandard,
                source = OnVariable,
                affected_values = [ActivePowerVariable],
            ),
        ],
    ),
)

sim = Simulation(
    sequence = sequence,
    name = "Sim",
    steps = 5,
    models = models,
    simulation_folder = mktempdir(cleanup=true),
)
```
"""
mutable struct Simulation
    steps::Int
    models::SimulationModels
    initial_time::Union{Nothing, Dates.DateTime}
    sequence::SimulationSequence
    simulation_folder::String
    name::String
    compress_outputs::Bool
    internal::Union{Nothing, SimulationInternal}

    function Simulation(;
        sequence::SimulationSequence,
        name::String,
        steps::Int,
        models::SimulationModels,
        simulation_folder::AbstractString,
        initial_time = nothing,
        compress_outputs::Bool = false,
    )
        for model in get_decision_models(models)
            if get_sequence_uuid(model) != sequence.uuid
                model_name = get_name(model)
                throw(
                    IS.ConflictingInputsError(
                        "The decision model definition for $model_name doesn't correspond to the simulation sequence",
                    ),
                )
            end
        end
        em = get_emulation_model(models)
        if !isnothing(em)
            if get_sequence_uuid(em) != sequence.uuid
                model_name = get_name(em)
                throw(
                    IS.ConflictingInputsError(
                        "The emulation model definition for $model_name doesn't correspond to the simulation sequence",
                    ),
                )
            end
        end
        new(
            steps,
            models,
            initial_time,
            sequence,
            simulation_folder,
            name,
            compress_outputs,
            nothing,
        )
    end
end

###################### Simulation Accessor Functions ####################
get_initial_time(sim::Simulation) = sim.initial_time
get_sequence(sim::Simulation) = sim.sequence
get_allow_different_components(sim::Simulation) =
    get_allow_different_components(get_sequence(sim))
get_steps(sim::Simulation) = sim.steps
IOM.get_current_time(sim::Simulation) = get_current_time(get_simulation_state(sim))
get_simulation_model(s::Simulation, name) = get_simulation_model(get_models(s), name)
get_models(sim::Simulation) = sim.models
get_simulation_dir(sim::Simulation) = dirname(sim.internal.logs_dir)
get_simulation_files_dir(sim::Simulation) = sim.internal.sim_files_dir
get_simulation_status(sim::Simulation) = sim.internal.status
get_simulation_build_status(sim::Simulation) = sim.internal.build_status
get_simulation_state(sim::Simulation) = sim.internal.simulation_state
get_models_dir(sim::Simulation) = sim.internal.models_dir

IOM.get_interval(sim::Simulation, name::Symbol) = get_interval(sim.sequence, name)

function get_simulation_time(sim::Simulation, problem_number::Int)
    return sim.internal.date_ref[problem_number]
end

get_ini_cond_chronology(sim::Simulation) = get_sequence(sim).ini_cond_chronology
get_name(sim::Simulation) = sim.name
get_simulation_folder(sim::Simulation) = sim.simulation_folder
get_compress_outputs(sim::Simulation) = sim.compress_outputs

"""
    get_outputs_folder(sim::Simulation)

Return the folder that holds the outputs of the built run of `sim`.
Throws `ArgumentError` if `sim` has not been built.

See also: [`get_outputs_folder(::AbstractString, ::AbstractString)`](@ref)
"""
function get_outputs_folder(sim::Simulation)
    if isnothing(sim.internal) ||
       get_simulation_build_status(sim) != SimulationBuildStatus.BUILT
        throw(ArgumentError("Simulation $(get_name(sim)) has not been built"))
    end
    return sim.internal.outputs_dir
end

"""
    get_outputs_folder(simulation_folder::AbstractString, name::AbstractString)

Return the folder that holds the outputs of the latest run of the simulation `name` in
`simulation_folder`.
Throws `ArgumentError` if no run folder of `name` exists.

See also: [`get_outputs_folder(::Simulation)`](@ref)
"""
function get_outputs_folder(simulation_folder::AbstractString, name::AbstractString)
    number = _latest_run_number(simulation_folder, name)
    return joinpath(_run_folder(simulation_folder, name, number), OUTPUTS_DIR)
end

get_execution_order(sim::Simulation) = get_sequence(sim).execution_order
get_current_execution_index(sim::Simulation) = get_sequence(sim).current_execution_index
get_recorder_folder(sim::Simulation) = sim.internal.recorder_dir
get_rng(sim::Simulation) = sim.internal.rng

set_simulation_status!(sim::Simulation, status) = sim.internal.status = status
set_simulation_build_status!(sim::Simulation, status::SimulationBuildStatus.Value) =
    sim.internal.build_status = status

function set_current_time!(sim::Simulation, val::Dates.DateTime)
    set_current_time!(get_simulation_state(sim), val)
    return
end

function _get_simulation_initial_times!(sim::Simulation)
    model_initial_times = OrderedDict{Int, Vector{Dates.DateTime}}()
    sim_ini_time = get_initial_time(sim)
    for (model_number, model) in enumerate(get_models(sim).decision_models)
        system = get_system(model)
        model_interval = get_interval(get_settings(model))
        if model_interval == UNSET_INTERVAL
            interval_kwarg = (;)
        else
            interval_kwarg = (; interval = model_interval)
        end
        model_horizon = get_horizon(model)
        system_horizon = PSY.get_forecast_horizon(system; interval_kwarg...)
        system_interval = PSY.get_forecast_interval(system; interval_kwarg...)
        if model_horizon > system_horizon
            throw(
                IS.ConflictingInputsError(
                    "$(get_name(model)) model horizon: $(Dates.canonicalize(model_horizon)) and forecast horizon: $(Dates.canonicalize(system_horizon)) are not compatible",
                ),
            )
        end
        model_initial_times[model_number] =
            PSY.get_forecast_initial_times(system; interval_kwarg...)
        for (ix, element) in enumerate(@view model_initial_times[model_number][1:(end - 1)])
            if !(element + system_interval == model_initial_times[model_number][ix + 1])
                throw(
                    IS.ConflictingInputsError(
                        "The sequence of forecasts in the model's systems are invalid",
                    ),
                )
            end
        end
        if !isnothing(sim_ini_time) && sim_ini_time ∉ model_initial_times[model_number]
            throw(
                IS.ConflictingInputsError(
                    "The specified simulation initial_time $sim_ini_time isn't contained in model $(get_name(model)).
Manually provided initial times have to be compatible with the specified interval and horizon in the models.",
                ),
            )
        end
    end
    if isnothing(get_initial_time(sim))
        sim.initial_time = model_initial_times[1][1]
        @debug("Initial Simulation timestamp will be infered from the data. \\
               Initial Simulation timestamp set to $(sim.initial_time)")
    end
    if !isnothing(get_models(sim).emulation_model)
        em = get_models(sim).emulation_model
        system = get_system(em)
        resolution = get_resolution(em)
        ini_time, ts_length = get_single_time_series_consistency(system, resolution)
        em_available_times = range(ini_time; step = resolution, length = ts_length)
        if get_initial_time(sim) ∉ em_available_times
            throw(
                IS.ConflictingInputsError(
                    "The simulation initial_time $sim_ini_time isn't contained in the
                    emulation model $(get_name(em)).",
                ),
            )
        else
            model_initial_times[length(model_initial_times) + 1] = [sim.initial_time]
        end
    end
    set_current_time!(sim, sim.initial_time)
    return model_initial_times
end

function _check_steps(
    sim::Simulation,
    model_initial_times::OrderedDict{Int, Vector{Dates.DateTime}},
)
    sequence = get_sequence(sim)
    execution_order = get_execution_order(sequence)
    for (model_number, model) in enumerate(get_models(sim).decision_models)
        execution_counts = get_executions(model)
        # Checks the consistency between two methods of calculating the number of executions
        total_model_executions = count(==(model_number), execution_order)
        @assert_op total_model_executions == execution_counts

        forecast_count = length(model_initial_times[model_number])
        if get_steps(sim) * execution_counts > forecast_count
            throw(
                IS.ConflictingInputsError(
                    "The number of available time series ($(forecast_count)) is not enough to perform the
desired amount of simulation steps ($(sim.steps*execution_counts)).",
                ),
            )
        end
    end
    return
end

function _check_folder(sim::Simulation)
    folder = get_simulation_folder(sim)
    !isdir(folder) &&
        throw(IS.ConflictingInputsError("Specified folder = $folder is not valid"))
    try
        mkdir(joinpath(folder, "fake"))
        rm(joinpath(folder, "fake"))
    catch e
        throw(IS.ConflictingInputsError("Specified folder does not have write access [$e]"))
    end
end

# `Nothing` initial condition values encode a device-level trait (e.g. a must-run unit has
# no meaningful `InitialTimeDurationOn`), not a per-model computation, so every model must
# agree on whether the value is present. Dispatch on `Nothing` instead of an `isa` check.
_ic_value_is_missing(::Nothing) = true
_ic_value_is_missing(::Any) = false

# Determine whether a set of per-model values for one initial condition are reconciled:
# all missing is consistent by definition, all present compares numerically, and a mix of
# missing/present is a real mismatch that must be reported like any other disagreement.
function _ic_values_reconciled(all_values::Vector)
    missing_flags = _ic_value_is_missing.(all_values)
    if all(missing_flags)
        return true
    end
    if any(missing_flags)
        return false
    end
    ref_value = first(all_values)
    return allequal(isapprox.(all_values, ref_value; atol = ABSOLUTE_TOLERANCE))
end

# Compare initial conditions for all `InitialConditionType`s with the
# `requires_reconciliation` trait across `models`, log @info messages for mismatches.
# Each component is compared across the models that hold it.
function _initial_conditions_reconciliation!(
    models::Vector{<:IOM.AbstractOptimizationModel})
    model_names = get_name.(models)
    has_mismatches = false
    @info "Reconciling initial conditions across models $(join(model_names, ", "))"
    # all_ic_keys: all the `ICKey`s that appear in any of the models
    all_ic_keys = union(keys.(get_initial_conditions.(models))...)
    # all_ic_values: Dict{ICKey, Dict{model_index, Dict{component_name, ic_value}}}
    all_ic_values = Dict()
    for ic_key in all_ic_keys
        if !requires_reconciliation(get_entry_type(ic_key))
            @debug "Skipping initial conditions reconciliation for $(get_entry_type(ic_key)) due to false requires_reconciliation"
            continue
        end
        # ic_vals_per_model: Dict{model_index, Dict{component_name, ic_value}}
        ic_vals_per_model = Dict()
        for (i, model) in enumerate(models)
            ics = PSI.get_initial_conditions(model)
            haskey(ics, ic_key) || continue
            # ic_vals_per_component: Dict{component_name, ic_value}
            ic_vals_per_component =
                Dict(
                    get_name(IOM.get_component(ic)) => get_condition(ic) for
                    ic in ics[ic_key]
                )
            ic_vals_per_model[i] = ic_vals_per_component
        end

        component_names = union(Set.(keys.(values(ic_vals_per_model)))...)
        for component_name in sort!(collect(component_names))
            holders = [
                (model_i, result) for
                (model_i, result) in sort(collect(ic_vals_per_model); by = first) if
                haskey(result, component_name)
            ]
            length(holders) < 2 && continue
            all_values = [result[component_name] for (_, result) in holders]
            if !_ic_values_reconciled(all_values)
                has_mismatches = true
                mismatch_msg = "For IC key $ic_key, mismatch on component $component_name:"
                for (model_i, result) in holders
                    mismatch_msg *= "\n\t$(model_names[model_i]): $(result[component_name])"
                end
                @info mismatch_msg
            end
        end
        all_ic_values[ic_key] = ic_vals_per_model
    end

    # TODO now that we have found the initial conditions mismatches, we must fix them
    if has_mismatches
        @warn "Models have initial condition mismatches; reconciliation is not yet implemented"
    end

    return all_ic_values
end

function _prepare_model_for_simulation!(
    model::IOM.AbstractOptimizationModel,
    sim::Simulation,
)
    initial_time = get_initial_time(sim)
    set_initial_time!(model, initial_time)
    output_dir = joinpath(get_models_dir(sim), string(get_name(model)))
    mkpath(output_dir)
    set_output_dir!(model, output_dir)
    return initial_time
end

function _build_single_model_for_simulation(
    model::DecisionModel,
    sim::Simulation,
    model_number::Int,
)
    initial_time = _prepare_model_for_simulation!(model, sim)
    try
        # TODO-PJ: Temporary while are able to switch from PJ to POI
        container = get_optimization_container(model)
        container.built_for_recurrent_solves = true
        _prepare_feedforwards!(sim, model)
        POM.build_model!(model)
        sim.internal.date_ref[model_number] = initial_time
        set_status!(model, ModelBuildStatus.BUILT)
        _pre_solve_model_checks(model)
    catch
        set_status!(model, ModelBuildStatus.FAILED)
        @error "Failed to build $(get_name(model))"
        rethrow()
    end
    return
end

function _build_decision_models!(sim::Simulation)
    TimerOutputs.@timeit BUILD_PROBLEMS_TIMER "Build Decision Problems" begin
        decision_models = get_decision_models(get_models(sim))
        #TODO: Re-enable Threads.@threads with proper implementation of the timer.
        for model_n in 1:length(decision_models)
            TimerOutputs.@timeit BUILD_PROBLEMS_TIMER "Problem $(get_name(decision_models[model_n]))" begin
                _build_single_model_for_simulation(decision_models[model_n], sim, model_n)
            end
        end
    end
    return
end

function _build_emulation_model!(sim::Simulation)
    model = get_emulation_model(get_models(sim))

    if isnothing(model)
        return
    end

    try
        initial_time = _prepare_model_for_simulation!(model, sim)
        _prepare_feedforwards!(sim, model)
        TimerOutputs.@timeit BUILD_PROBLEMS_TIMER "Problem Emulation $(get_name(model))" begin
            POM.build_model!(model)
        end
        sim.internal.date_ref[length(sim.internal.date_ref) + 1] = initial_time
        set_status!(model, ModelBuildStatus.BUILT)
    catch
        set_status!(model, ModelBuildStatus.FAILED)
        rethrow()
    end
    return
end

function _initialize_simulation_state!(sim::Simulation)
    step_resolution = get_step_resolution(get_sequence(sim))
    simulation_models = get_models(sim)
    sim_state = get_simulation_state(sim)
    set_allow_different_components!(sim_state, get_allow_different_components(sim))
    initialize_simulation_state!(
        sim_state,
        simulation_models,
        step_resolution,
        get_initial_time(sim),
    )
    return
end

# The columns `model` writes for `key`; the component axis comes first.
function _model_columns(model::IOM.AbstractOptimizationModel, key::OptimizationContainerKey)
    container = get_optimization_container(model)
    value = getfield(container, get_store_container_type(key))[key]
    return get_column_names_from_axis_array(key, _output_source(model, key, value))
end

function _writes_key(model::IOM.AbstractOptimizationModel, key::OptimizationContainerKey)
    should_write_resulting_value(key) || return false
    container = get_optimization_container(model)
    return haskey(getfield(container, get_store_container_type(key)), key)
end

function _check_emulator_resolution(models::SimulationModels)
    em = get_emulation_model(models)
    isnothing(em) && return
    em_resolution = get_resolution(em)
    coarser = [
        m for m in get_decision_models(models) if em_resolution > get_resolution(m)
    ]
    isempty(coarser) && return
    offenders = join(
        ["$(get_name(m)) ($(Dates.canonicalize(get_resolution(m))))" for m in coarser],
        ", ",
    )
    throw(
        IS.ConflictingInputsError(
            "The emulation model $(get_name(em)) has resolution \
             $(Dates.canonicalize(em_resolution)), which is coarser than the resolution of \
             the decision model(s): $offenders. The emulation model resolution must be \
             equal to or finer than every decision model resolution.",
        ),
    )
end

function _build!(
    sim::Simulation;
    setup_simulation_partitions = false,
    partitions = nothing,
    index = nothing,
)
    set_simulation_build_status!(sim, SimulationBuildStatus.IN_PROGRESS)
    _check_emulator_resolution(get_models(sim))
    problem_initial_times = _get_simulation_initial_times!(sim)
    sequence = get_sequence(sim)
    step_resolution = get_step_resolution(sequence)
    simulation_models = get_models(sim)
    if get_allow_different_components(sequence)
        @info "Models may hold different components; the simulation state holds every model's components."
    end

    if !isnothing(partitions) && !isnothing(index)
        step_range = get_absolute_step_range(partitions, index)
        sim.initial_time += step_resolution * (step_range.start - 1)
        set_current_time!(sim.internal.simulation_state, sim.initial_time)
        sim.steps = length(step_range)
        @info "Set parameters for simulation partition" index sim.initial_time sim.steps
    end

    for (ix, model) in enumerate(get_decision_models(simulation_models))
        problem_interval = get_interval(sequence, model)
        # Note to devs: Here we are setting the number of operations problem executions we
        # will see for every step of the simulation. The step of the simulation is determined
        # by the first decision problem interval
        if ix == 1
            set_executions!(model, 1)
        else
            if step_resolution % problem_interval != Dates.Millisecond(0)
                error(
                    "The $(get_name(model)) problem interval is not an integer fraction of the simulation step",
                )
            end
            set_executions!(model, Int(step_resolution / problem_interval))
        end
    end

    em = get_emulation_model(simulation_models)
    if !isnothing(em)
        em_resolution = get_resolution(em)
        set_executions!(em, get_steps(sim) * Int(step_resolution / em_resolution))
    end

    TimerOutputs.@timeit BUILD_PROBLEMS_TIMER "Check Steps" begin
        _check_steps(sim, problem_initial_times)
    end

    _fill_event_models!(sim)
    _build_decision_models!(sim)
    _build_emulation_model!(sim)
    _check_component_sets(sim)
    _initial_conditions_reconciliation!(get_decision_models(simulation_models))

    TimerOutputs.@timeit BUILD_PROBLEMS_TIMER "Initialize Simulation State" begin
        _initialize_simulation_state!(sim)
    end
    _check_state_sources(sim)

    TimerOutputs.@timeit BUILD_PROBLEMS_TIMER "Describe Outputs" begin
        _describe_simulation_outputs!(sim)
    end

    if setup_simulation_partitions
        TimerOutputs.@timeit BUILD_PROBLEMS_TIMER "Setup Simulation Partition" begin
            _setup_simulation_partitions(sim)
            # The join reopens this file and copies the partitions' outputs into it.
            close(_open_simulation_outputs(sim))
        end
    end

    return
end

function _set_simulation_internal!(
    sim::Simulation,
    partitions::Union{Nothing, SimulationPartitions},
    recorders,
    console_level,
    file_level,
)
    sim.internal = SimulationInternal(
        sim.steps,
        get_models(sim),
        get_simulation_folder(sim),
        get_name(sim),
        recorders,
        console_level,
        file_level;
        partitions = partitions,
    )
    return
end

function _setup_simulation_partitions(sim::Simulation)
    mkdir(sim.internal.partitions_dir)
    filename = joinpath(sim.internal.partitions_dir, "config.json")
    IS.to_json(sim.internal.partitions, filename; pretty = true)
    for i in 1:get_num_partitions(sim.internal.partitions)
        mkdir(joinpath(sim.internal.partitions_dir, string(i)))
    end
end

"""
Build the Simulation, problems and the related folder structure.

# Arguments

  - `sim::Simulation`: simulation object
  - `recorders::Vector{Symbol} = []`: recorder names to register
  - `console_level = Logging.Error`:
  - `file_level = Logging.Info`:
"""
function POM.build!(
    sim::Simulation;
    recorders = [],
    console_level = Logging.Error,
    file_level = Logging.Info,
    partitions::Union{Nothing, SimulationPartitions} = nothing,
    index = nothing,
)
    TimerOutputs.reset_timer!(BUILD_PROBLEMS_TIMER)
    TimerOutputs.@timeit BUILD_PROBLEMS_TIMER "Build Simulation" begin
        _check_folder(sim)
        _set_simulation_internal!(sim, partitions, recorders, console_level, file_level)
        make_dirs(sim.internal)
        if !isnothing(partitions) && isnothing(index)
            setup_simulation_partitions = true
        else
            setup_simulation_partitions = false
        end
        file_mode = "w"
        logger = configure_logging(sim.internal, file_mode)
        register_recorders!(sim.internal, file_mode)
        try
            Logging.with_logger(logger) do
                try
                    _build!(
                        sim;
                        setup_simulation_partitions = setup_simulation_partitions,
                        partitions = partitions,
                        index = index,
                    )
                    set_simulation_build_status!(sim, SimulationBuildStatus.BUILT)
                    set_simulation_status!(sim, RunStatus.INITIALIZED)
                catch e
                    @error "Simulation build failed" exception = (e, catch_backtrace())
                    set_simulation_build_status!(sim, SimulationBuildStatus.FAILED)
                    set_simulation_status!(sim, RunStatus.NOT_READY)
                    rethrow(e)
                end
            end
        finally
            unregister_recorders!(sim.internal)
            close(logger)
        end
    end
    @info "\n$(BUILD_PROBLEMS_TIMER)\n"
    return get_simulation_build_status(sim)
end

function _apply_warm_start!(model::IOM.AbstractOptimizationModel)
    container = get_optimization_container(model)
    # Setting a start value discards the solver's solution, so read every value first.
    variables = get_variables(container)
    values = Dict(key => IOM.lookup_value(container, key) for key in keys(variables))
    for (key, variable) in variables
        JuMP.set_start_value.(variable, values[key])
    end
    return
end

function _get_next_problem_initial_time(sim::Simulation, model_name::Symbol)
    current_time = get_current_time(sim)
    sequence = get_sequence(sim)
    current_exec_index = sequence.current_execution_index
    exec_order = get_execution_order(sequence)

    if length(exec_order) > 1 && (current_exec_index + 1 > length(exec_order)) # Moving to the next step
        next_initial_time = get_simulation_time(sim, exec_order[1])
    elseif length(exec_order) == 1 ||
           exec_order[current_exec_index + 1] == exec_order[current_exec_index] # Solving the same problem again
        current_model_interval = get_interval(sim.sequence, model_name)
        next_initial_time = current_time + current_model_interval
    else # Solving another problem next
        next_initial_time = get_simulation_time(sim, exec_order[current_exec_index + 1])
    end
    return next_initial_time
end

function _update_system_state!(sim::Simulation, model_name::Symbol)
    sim_state = get_simulation_state(sim)
    system_state = get_system_states(sim_state)
    decision_state = get_decision_states(sim_state)
    simulation_time = get_current_time(sim_state)
    next_stage_initial_time = _get_next_problem_initial_time(sim, model_name)

    for key in get_dataset_keys(decision_state)
        state_data = get_dataset(decision_state, key)
        last_update = get_update_timestamp(decision_state, key)

        if last_update > simulation_time
            error("Something went really wrong. Please report this error. \\
            last_update: $(last_update) \\
            simulation_time: $(simulation_time) \\
            key: $(encode_key_as_string(key))")
        end

        resolution = get_data_resolution(state_data)
        update_timestamp = max(next_stage_initial_time - resolution, simulation_time)
        system_update_timestamp = get_update_timestamp(system_state, key)
        if update_timestamp < system_update_timestamp
            error("The update overwrites more recent data with past data")
        elseif update_timestamp > system_update_timestamp &&
               _window_covers(state_data, update_timestamp)
            update_system_state!(system_state, key, decision_state, update_timestamp)
        end
    end
    _record_system_state_models!(sim_state)

    IS.@record :execution StateUpdateEvent(simulation_time, model_name, "SystemState")
    return
end

function _update_system_state!(sim::Simulation, model::DecisionModel, ::AbstractDict)
    _update_system_state!(sim, get_name(model))
    return
end

function _update_system_state!(
    sim::Simulation,
    model::EmulationModel,
    outputs::AbstractDict,
)
    simulation_time = get_current_time(sim)
    system_state = get_system_states(get_simulation_state(sim))
    model_name = get_name(model)
    for key in _ordered_state_keys(outputs)
        values = _state_input(key, outputs[key])
        update_system_state!(system_state, key, values, model_name, simulation_time)
    end
    IS.@record :execution StateUpdateEvent(simulation_time, model_name, "SystemState")
    return
end

function _update_simulation_state!(
    sim::Simulation,
    model::EmulationModel,
    outputs::AbstractDict,
)
    # Order of these operations matters. Do not reverse.
    # This will update the state with the emulator's own outputs first and then fill
    # the remaining values with the decision state.
    _record_solved_model!(get_simulation_state(sim), get_name(model))
    _update_system_state!(sim, model, outputs)
    _update_system_state!(sim, get_name(model))
    return
end

function _update_simulation_state!(
    sim::Simulation,
    model::DecisionModel,
    outputs::AbstractDict,
)
    state = get_simulation_state(sim)
    decision_states = get_decision_states(state)
    simulation_time = get_current_time(sim)
    model_params = get_store_params(model)
    model_name = get_name(model)
    for key in _ordered_state_keys(outputs)
        if !has_dataset(decision_states, key)
            error(
                "Decision model $model_name returned $(encode_key_as_string(key)), which \
                has no decision state dataset.",
            )
        end
        values = _state_input(key, outputs[key])
        update_decision_state!(
            state,
            key,
            values,
            simulation_time,
            model_params,
            model_name,
        )
    end
    _record_solved_model!(state, model_name)
    IS.@record :execution StateUpdateEvent(simulation_time, model_name, "DecisionState")
    return
end

"""
Default problem update function for most problems with no customization
"""
function update_model!(model::IOM.AbstractOptimizationModel, sim::Simulation)
    update_model!(model, get_simulation_state(sim), get_ini_cond_chronology(sim))
    if get_rebuild_model(model)
        IOM.rebuild_model!(model; initial_time = get_current_time(sim))
    end

    return
end

# Frees the model's JuMP model and solver copy. The parameter and initial condition values
# stay, because a rebuilt model's next build reads them.
function _release_built_model!(model::IOM.AbstractOptimizationModel)
    reset_optimization_model!(get_optimization_container(model))
    IOM.set_released!(model, true)
    return
end

# Frees everything a model holds for its solves, once it has no solve left in the simulation.
function _release_model!(model::IOM.AbstractOptimizationModel)
    _release_built_model!(model)
    container = get_optimization_container(model)
    empty!(IOM.get_parameters(container))
    empty!(IOM.get_initial_conditions(container))
    empty_time_series_cache!(model)
    return
end

# A rebuilt model builds again before each solve. Only the first model in the execution
# order uses its build from `build!`, because its first solve skips the update and rebuild.
function _release_waiting_models!(sim::Simulation)
    models = get_models(sim)
    execution_order = get_execution_order(sim)
    for model_number in unique(execution_order)
        model_number == first(execution_order) && continue
        model = get_simulation_model(models, model_number)
        if IOM.get_release_model(model) && get_rebuild_model(model)
            _release_built_model!(model)
        end
    end
    return
end

function _release_solved_model!(
    model::IOM.AbstractOptimizationModel,
    last_execution::Bool,
)
    if last_execution
        _release_model!(model)
    else
        _release_built_model!(model)
    end
    return
end

# Solves `model` for the execution that starts at `start_time`. `solve!(model)` also builds and
# writes the model, which the simulation does itself.
function _solve_simulation_model!(
    model::IOM.AbstractOptimizationModel,
    start_time::Dates.DateTime,
)
    solve_model!(model)
    IS.@assert_op get_current_time(model) == start_time
    # A solve that fails under `allow_fails` uses up its execution too.
    advance_execution_count!(model)
    wait_for_serialization!(model)
    return get_run_status(model)
end

function _execute!(
    sim::Simulation,
    w::IS.OutputsWriter;
    enable_progress_bar,
    disable_timer_outputs,
    results_channel,
)
    @assert !isnothing(sim.internal)

    set_simulation_status!(sim, RunStatus.RUNNING)
    execution_order = get_execution_order(sim)
    steps = get_steps(sim)
    num_executions = steps * length(execution_order)
    _release_waiting_models!(sim)
    sequence = get_sequence(sim)
    models = get_models(sim)
    descriptions = _outputs_descriptions(sim)

    prog_bar = ProgressMeter.Progress(num_executions; enabled = enable_progress_bar)
    disable_timer_outputs && TimerOutputs.disable_timer!(RUN_SIMULATION_TIMER)
    for step in 1:steps
        IS.@record :simulation_status SimulationStepEvent(
            IOM.get_current_time(sim),
            step,
            "start",
        )
        # This progress print is required to show the progress bar upfront
        ProgressMeter.update!(
            prog_bar,
            1;
            showvalues = [
                (:Step, 1),
                (:Problem, get_name(get_simulation_model(models, 1))),
                (:("Simulation Timestamp"), get_current_time(sim)),
            ],
        )
        for (ix, model_number) in enumerate(execution_order)
            model = get_simulation_model(models, model_number)
            model_name = get_name(model)
            set_current_time!(sim, sim.internal.date_ref[model_number])
            sequence.current_execution_index = ix
            current_time = get_current_time(sim)
            IS.@record :simulation_status ProblemExecutionEvent(
                current_time,
                step,
                model_name,
                "start",
            )

            progress_event = SimulationProgressEvent(;
                model_name = string(model_name),
                step = step,
                index = (step - 1) * length(execution_order) + ix,
                timestamp = get_current_time(sim),
                wall_time = Dates.now(),
                exec_time_s = 0.0,
            )
            ProgressMeter.update!(
                prog_bar,
                progress_event.index;
                showvalues = [
                    (:Step, progress_event.step),
                    (:Problem, model_name),
                    (:("Simulation Timestamp"), progress_event.timestamp),
                ],
            )

            start_time = time()
            try
                TimerOutputs.@timeit RUN_SIMULATION_TIMER "Execute $(model_name)" begin
                    if !is_built(model)
                        error("$(model_name) status is not ModelBuildStatus.BUILT")
                    end

                    # Is first run of first problem? Yes -> don't update problem

                    TimerOutputs.@timeit RUN_SIMULATION_TIMER "Update $(model_name)" begin
                        !(step == 1 && ix == 1) && update_model!(model, sim)
                    end

                    TimerOutputs.@timeit RUN_SIMULATION_TIMER "Solve $(model_name)" begin
                        status = _solve_simulation_model!(model, current_time)
                    end # Run problem Timer

                    TimerOutputs.@timeit RUN_SIMULATION_TIMER "Write Outputs $(model_name)" begin
                        desc = descriptions[model_name]
                        index = _execution_index(sim, model_number, step)
                        if status == RunStatus.SUCCESSFULLY_FINALIZED
                            outputs = IOM.write_solve_outputs!(w, desc, model, index)
                        else
                            IOM.write_failed_solve_outputs!(w, desc, model, index)
                        end
                    end

                    TimerOutputs.@timeit RUN_SIMULATION_TIMER "Update State" begin
                        if status == RunStatus.SUCCESSFULLY_FINALIZED
                            # TODO: _update_simulation_state! can use performance improvements
                            _update_simulation_state!(sim, model, outputs)
                            if model_number == execution_order[end]
                                _update_system_state!(sim, model, outputs)
                                # Called last so the state update is written AFTER the
                                # models run.
                                apply_simulation_events!(sim)
                            end
                        end
                    end

                    sim.internal.run_count[step][model_number] += 1
                    sim.internal.date_ref[model_number] +=
                        get_interval(sequence, model_name)

                    IS.@record :simulation_status ProblemExecutionEvent(
                        IOM.get_current_time(sim),
                        step,
                        model,
                        "done",
                        time() - start_time,
                    )

                    # _apply_warm_start! can only be called once all the operations that read solutions
                    # from the optimization container have been called.
                    # See https://github.com/Sienna-Platform/PowerSimulations.jl/pull/793#discussion_r761545526
                    # for reference
                    # A released model loses its JuMP model, so it skips the warm start.
                    # A failed solve can have NaN values, so the model keeps the start
                    # values of its last successful solve.
                    last_execution =
                        step == steps && ix == findlast(==(model_number), execution_order)
                    if status == RunStatus.SUCCESSFULLY_FINALIZED
                        if IOM.get_release_model(model) &&
                           (last_execution || get_rebuild_model(model))
                            _release_solved_model!(model, last_execution)
                        elseif warm_start_enabled(model)
                            _apply_warm_start!(model)
                        end
                    end
                end #execution problem timer
            catch
                IS.@record :simulation_status ProblemExecutionEvent(
                    current_time,
                    step,
                    model,
                    "failed",
                    time() - start_time,
                )
                rethrow()
            end
            progress_event.exec_time_s = time() - start_time
            if !isnothing(results_channel)
                put!(results_channel, SimulationIntermediateResult(progress_event))
            end
        end # execution order for loop
        flush(w)

        IS.@record :simulation_status SimulationStepEvent(
            IOM.get_current_time(sim),
            step,
            "done",
        )
    end # Steps for loop
    return
end

# Any error after the open leaves the outputs file closed and marked `FAILED`.
function _execute_with_outputs!(sim::Simulation; kwargs...)
    w = _open_simulation_outputs(sim)
    try
        _execute!(sim, w; kwargs...)
        IS.finalize!(w; status = RunStatus.SUCCESSFULLY_FINALIZED)
    catch
        IS.abort!(w)
        rethrow()
    end
    return
end

"""
Solves the simulation model for sequential Simulations.

# Arguments

  - `sim::Simulation=sim`: simulation object created by Simulation()
  - `enable_progress_bar`: `true` shows a progress bar; the default shows it when standard
    error is a terminal
  - `disable_timer_outputs::Bool = false`: `true` turns off the timers of the run
  - `results_channel = nothing`: channel that receives a `SimulationIntermediateResult` after
    each solve

The run writes its outputs to the folder that [`get_outputs_folder`](@ref) returns.

A model built with `release_model = true` frees its JuMP model and solver copy once the
simulation no longer needs them, to lower the simulation's peak memory:

  - with `rebuild_model = true`, the model is released after each solve and while it waits
    for its first solve, and is built again before each solve;
  - with `rebuild_model = false`, the model is released after its last solve.

A model's last solve also frees its parameter and initial condition values and its time
series cache. Its outputs stay in the outputs file, but the model itself cannot be
inspected after the simulation: reading its JuMP model raises an error.

# Example
```julia
build!(sim)
execute!(sim; enable_progress_bar = true)
```
"""
function execute!(
    sim::Simulation;
    enable_progress_bar = progress_meter_enabled(),
    disable_timer_outputs = false,
    results_channel = nothing,
)
    file_mode = "a"
    logger = configure_logging(sim.internal, file_mode)
    register_recorders!(sim.internal, file_mode)

    sim_build_status = get_simulation_build_status(sim)
    sim_run_status = get_simulation_status(sim)
    if (sim_build_status != SimulationBuildStatus.BUILT) ||
       (sim_run_status != RunStatus.INITIALIZED)
        error(
            "Simulation build status $sim_build_status, or Simulation run status $sim_run_status, are invalid, you need to rebuild the simulation",
        )
    end
    try
        Logging.with_logger(logger) do
            try
                TimerOutputs.reset_timer!(RUN_SIMULATION_TIMER)
                TimerOutputs.@timeit RUN_SIMULATION_TIMER "Execute Simulation" begin
                    _execute_with_outputs!(
                        sim;
                        enable_progress_bar = enable_progress_bar,
                        disable_timer_outputs = disable_timer_outputs,
                        results_channel = results_channel,
                    )
                end
                @info ("\n$(RUN_SIMULATION_TIMER)\n")
                set_simulation_status!(sim, RunStatus.SUCCESSFULLY_FINALIZED)
            catch e
                set_simulation_status!(sim, RunStatus.FAILED)
                @error "simulation failed" exception = (e, catch_backtrace())
            end
        end
    finally
        _empty_problem_caches!(sim)
        unregister_recorders!(sim.internal)
        close(logger)
    end

    return get_simulation_status(sim)
end

function _empty_problem_caches!(sim::Simulation)
    models = get_models(sim)
    for model in get_decision_models(models)
        empty_time_series_cache!(model)
    end
    return
end

# The next two structs allow a parent process to monitor the simulation progress.
# They may eventually be extended to pass result data back to the parent.

Base.@kwdef mutable struct SimulationProgressEvent
    model_name::String
    step::Int
    index::Int
    timestamp::Dates.DateTime
    wall_time::Dates.DateTime
    exec_time_s::Float64
end

struct SimulationIntermediateResult
    progress_event::SimulationProgressEvent
end
