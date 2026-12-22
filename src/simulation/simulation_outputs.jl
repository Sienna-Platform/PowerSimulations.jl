_outputs_descriptions(sim::Simulation) = sim.internal.outputs_descriptions

function _num_executions(sim::Simulation, model_name::Symbol)
    return get_steps(sim) * get_sequence(sim).executions_by_model[model_name]
end

# The distinct models of the run, emulator included, in the order of their first execution.
function _run_models(sim::Simulation)
    models = get_models(sim)
    return IOM.AbstractOptimizationModel[
        get_simulation_model(models, ix) for ix in unique(get_execution_order(sim))
    ]
end

_execution_order_names(sim::Simulation) =
    String[string(get_name(model)) for model in _run_models(sim)]

function _describe_simulation_outputs!(sim::Simulation)
    descriptions = _outputs_descriptions(sim)
    for model in _run_models(sim)
        model_name = get_name(model)
        descriptions[model_name] = IOM.describe_model_outputs(
            model,
            _num_executions(sim, model_name);
            compress_outputs = get_compress_outputs(sim),
        )
    end
    IS.validate_document(_outputs_document(sim))
    return
end

_outputs_producer() = IS.ProducerInfo(
    "PowerSimulations",
    string(pkgversion(@__MODULE__)),
    "julia $(VERSION)",
)

# Models can share one System, which is stored once.
function _distinct_systems(sim::Simulation)
    systems = OrderedDict{String, PSY.System}()
    for model in _run_models(sim)
        system = get_system(model)
        get!(systems, string(get_system_uuid(system)), system)
    end
    return systems
end

# `created_at` is the time of this call, so the document is built again when the file opens.
function _outputs_document(sim::Simulation)
    descriptions = _outputs_descriptions(sim)
    systems = Dict{String, String}(
        uuid => IS.system_bundle_dirname(uuid) for uuid in keys(_distinct_systems(sim))
    )
    outputs_models = IS.OutputsModel[
        IOM.get_outputs_model(descriptions[get_name(model)]) for model in _run_models(sim)
    ]
    params = IS.Simulation.SimulationParams(
        get_initial_time(sim),
        Dates.Millisecond(get_step_resolution(get_sequence(sim))),
        get_steps(sim),
        _execution_order_names(sim),
    )
    return IS.OutputsDocument(
        "simulation",
        _outputs_producer(),
        systems,
        outputs_models,
        params,
    )
end

function _outputs_axis_data(sim::Simulation)
    axis_data = Dict{Tuple{String, String}, IS.AbstractAxisData}()
    for description in values(_outputs_descriptions(sim))
        merge!(axis_data, IOM.get_axis_data(description))
    end
    return axis_data
end

# The number of positions that the run writes for `model`: its executions, or the rows of a
# model that has only a time axis.
function _run_axis_length(model::IS.OutputsModel)
    for name in (IS.axis_name(IS.ExecutionAxis), IS.axis_name(IS.TimeAxis))
        ix = findfirst(axis -> IS.axis_name(axis) == name, model.axes)
        if !isnothing(ix)
            return IS.axis_length(model.axes[ix])
        end
    end
    throw(
        ArgumentError(
            "Model $(IS.get_name(model)) has no execution axis and no time axis in its outputs",
        ),
    )
end
