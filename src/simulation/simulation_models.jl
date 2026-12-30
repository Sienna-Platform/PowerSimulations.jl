"""
    SimulationModels(
        decision_models::Vector{<:DecisionModel},
        emulation_models::Union{Nothing, EmulationModel}
    )

Stores the OperationProblem definitions to be used in the simulation. When creating the
SimulationModels, the order in which the models are created determines the order on which
the simulation is executed.

# Arguments

  - `decision_models::Vector{<:DecisionModel}`: Vector of decision models.
  - `emulation_models::Union{Nothing, EmulationModel}`: Optional argument to include
   an EmulationModel in the Simulation. Its resolution must be equal to or finer than the
   resolution of every decision model; `build!` throws `IS.ConflictingInputsError`
   otherwise.

# Example

```julia
template_uc = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetwork))
set_device_model!(template_uc, ThermalStandard, ThermalBasicUnitCommitment)
template_ed = PowerOperationsProblemTemplate(NetworkModel(CopperPlateNetwork))
set_device_model!(template_ed, ThermalStandard, ThermalBasicDispatch)
my_decision_model_uc = DecisionModel(template_1, sys_uc, optimizer, name = "UC")
my_decision_model_ed = DecisionModel(template_ed, sys_ed, optimizer, name = "ED")
models = SimulationModels(
    decision_models = [
        my_decision_model_uc,
        my_decision_model_ed
    ]
)
```
"""
mutable struct SimulationModels
    decision_models::Vector{<:DecisionModel}
    emulation_model::Union{Nothing, EmulationModel}

    function SimulationModels(
        decision_models::Vector,
        emulation_model::Union{Nothing, EmulationModel} = nothing,
    )
        all_names = [get_name(x) for x in decision_models]
        !isnothing(emulation_model) && push!(all_names, get_name(emulation_model))
        if !allunique(all_names)
            error("All model names must be unique: $all_names")
        end

        return new(decision_models, emulation_model)
    end
end

function SimulationModels(
    decision_models::DecisionModel,
    emulation_model::Union{Nothing, EmulationModel} = nothing,
)
    return SimulationModels([decision_models], emulation_model)
end

function SimulationModels(;
    decision_models,
    emulation_model::Union{Nothing, EmulationModel} = nothing,
)
    return SimulationModels(decision_models, emulation_model)
end

function get_simulation_model(models::SimulationModels, name::Symbol)
    for model in models.decision_models
        if get_name(model) == name
            return model
        end
    end
    em = models.emulation_model
    if !isnothing(em)
        if get_name(em) == name
            return em
        end
    end

    error("Model $name not stored in SimulationModels")
end

function get_simulation_model(models::SimulationModels, index::Int)
    n_decision_models = length(get_decision_models(models))
    if index == n_decision_models + 1
        return models.emulation_model
    elseif index <= n_decision_models
        return get_decision_models(models)[index]
    else
        error("Model number $index is invalid")
    end
end

get_decision_models(models::SimulationModels) = models.decision_models
get_emulation_model(models::SimulationModels) = models.emulation_model

# The window grid a decision model resolved from its data.
_window_parameters(model::DecisionModel)::IS.ForecastParameters =
    IOM.get_time_series_parameters(
        IOM.get_model_time_series(get_optimization_container(model)),
    )

function determine_horizons!(models::SimulationModels)
    horizons = OrderedDict{Symbol, Dates.Millisecond}()
    for model in models.decision_models
        horizons[get_name(model)] = _window_parameters(model).horizon
    end
    em = models.emulation_model
    if !isnothing(em)
        resolution = get_resolution(em)
        horizons[get_name(em)] = resolution
    end
    return horizons
end

function determine_intervals(models::SimulationModels)
    intervals = OrderedDict{Symbol, Dates.Millisecond}()
    for model in models.decision_models
        interval = get_interval(get_settings(model))
        if interval == UNSET_INTERVAL
            parameters = _window_parameters(model)
            # A zero stored interval marks a single window, which spans the horizon.
            if iszero(parameters.interval)
                interval = Dates.Millisecond(parameters.horizon)
            else
                interval = Dates.Millisecond(parameters.interval)
            end
        end
        if interval == Dates.Millisecond(0)
            throw(IS.InvalidValue("Model $(get_name(model)) interval not set correctly"))
        end
        intervals[get_name(model)] = IS.time_period_conversion(interval)
    end
    em = models.emulation_model
    if !isnothing(em)
        emulator_interval = get_resolution(em)
        if emulator_interval == Dates.Millisecond(0)
            throw(IS.InvalidValue("Emulator Resolution not set correctly"))
        end
        intervals[get_name(em)] = IS.time_period_conversion(emulator_interval)
    end
    return intervals
end

function determine_resolutions(models::SimulationModels)
    resolutions = OrderedDict{Symbol, Dates.Millisecond}()
    for model in models.decision_models
        resolution = get_resolution(model)
        if resolution == UNSET_RESOLUTION
            throw(
                IS.InvalidValue("Resolution of model $(get_name(model)) not set correctly"),
            )
        end
        resolutions[get_name(model)] = IS.time_period_conversion(resolution)
    end
    em = models.emulation_model
    if !isnothing(em)
        emulator_resolution = get_resolution(em)
        resolutions[get_name(em)] = IS.time_period_conversion(emulator_resolution)
    end
    return resolutions
end

function initialize_simulation_internals!(models::SimulationModels, uuid::Base.UUID)
    for (ix, model) in enumerate(get_decision_models(models))
        set_simulation_number!(model, ix)
        set_sequence_uuid!(model, uuid)
    end
    em = get_emulation_model(models)
    if !isnothing(em)
        ix = length(get_decision_models(models)) + 1
        set_simulation_number!(em, ix)
        set_sequence_uuid!(em, uuid)
    end
    return
end

function get_all_models(models::SimulationModels)
    all_models = IOM.AbstractOptimizationModel[get_decision_models(models)...]
    em = get_emulation_model(models)
    if !isnothing(em)
        push!(all_models, em)
    end
    return all_models
end

get_model_names(models::SimulationModels) = get_name.(get_all_models(models))
