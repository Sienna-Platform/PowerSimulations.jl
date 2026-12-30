# The update edits the objective and rows in place only if the model does not rebuild.
# A rebuilt model reads its parameter values in the next build. The old build can lack
# the terms of a new step's curves, for example a bid offered only on a later day.
# A released model has an empty JuMP model.
_edits_in_place(container::OptimizationContainer) =
    !IOM.get_rebuild_model(IOM.get_settings(container))

# The model that gives the formulation and the series names of a component type.
_component_model(template, ::Type{D}) where {D <: PSY.Component} = get_model(template, D)

# The sense that the curve of a component must fit in a window.
_window_sense(::ParameterKey{T}, ::PSY.Component) where {T} = get_pwl_cost_sense(T)
_window_sense(
    key::ParameterKey{T, <:IOM.ComponentPairKey},
    ::PSY.Component,
) where {T} = ReserveOffer(key.meta)

# The build and the rebuild check the curvature of only the values that they read. Slopes and
# breakpoints share one series, so only the breakpoint update checks it.
_check_window(::ParameterKey, ::PSY.Component, values) = nothing
_check_window(
    key::ParameterKey{T},
    component::PSY.Component,
    values,
) where {T <: AbstractPiecewiseLinearBreakpointParameter} =
    validate_pwl_cost_series(_window_sense(key, component), component, values)

# The series that the build read for the rows of a cost parameter. The series of a reserve
# offer has the name of its service.
_cost_series(container, template, ::ParameterKey{T, D}, components) where {T, D} =
    POM.find_cost_series(container, T, components, _component_model(template, D))
_cost_series(
    container,
    template,
    key::ParameterKey{T, <:IOM.ComponentPairKey},
    components,
) where {T} = require_series(container, components, key.meta)

# Write the values of the new window. `rewrite_variant_costs!` then writes the costs.
function _update_cost_parameter!(
    container::OptimizationContainer,
    model::IOM.AbstractOptimizationModel,
    key::ParameterKey{T},
    ::Type{D},
) where {T <: ObjectiveFunctionParameter, D <: PSY.Component}
    parameter = get_parameter(container, key)
    components =
        _built_components(get_parameter_array(parameter), D, T, get_system(model))
    series = _cost_series(container, get_template(model), key, components)
    IS.@assert_op length(series) == length(components)
    for (i, s) in enumerate(series)
        values = read_model_window!(container, s, get_current_time(model))
        _check_window(key, components[i], values)
        set_parameter_row!(container, T, parameter, i, values)
    end
    return
end

IOM.update_container_parameter_values!(
    container::OptimizationContainer,
    model::IOM.AbstractOptimizationModel,
    key::ParameterKey{T, D},
    ::DatasetContainer{InMemoryDataset},
) where {T <: ObjectiveFunctionParameter, D <: PSY.Component} =
    _update_cost_parameter!(container, model, key, D)

# A demand curve of a reserve. This method also prevents an ambiguity.
IOM.update_container_parameter_values!(
    container::OptimizationContainer,
    model::IOM.AbstractOptimizationModel,
    key::ParameterKey{T, S},
    ::DatasetContainer{InMemoryDataset},
) where {T <: ObjectiveFunctionParameter, S <: PSY.Service} =
    _update_cost_parameter!(container, model, key, S)

# Per-device reserve offers: one parameter for each device type, service type and service.
IOM.update_container_parameter_values!(
    container::OptimizationContainer,
    model::IOM.AbstractOptimizationModel,
    key::ParameterKey{T, IOM.ComponentPairKey{D, S}},
    ::DatasetContainer{InMemoryDataset},
) where {T <: ObjectiveFunctionParameter, D <: PSY.Component, S <: PSY.Service} =
    _update_cost_parameter!(container, model, key, D)

"""
Write the cost terms that change with time again, after the reset that precedes an in-place
update. The writers of the build read the parameter values just written, so an updated model
is equal to a fresh build.
"""
function rewrite_variant_costs!(model::IOM.AbstractOptimizationModel)
    container = get_optimization_container(model)
    system = get_system(model)
    for device_model in values(IOM.get_device_models(get_template(model)))
        _rewrite_variant_costs!(container, device_model, system)
    end
    for key in keys(get_parameters(container))
        _rewrite_curve_costs!(container, key, model)
    end
    return
end

# The slopes and the breakpoints make one curve. The slope parameter writes it.
_rewrite_curve_costs!(::OptimizationContainer, ::ParameterKey, model) = nothing

function _rewrite_curve_costs!(
    container::OptimizationContainer,
    key::ParameterKey{P, D},
    model::IOM.AbstractOptimizationModel,
) where {P <: AbstractPiecewiseLinearSlopeParameter, D <: PSY.Component}
    F = IOM.get_formulation(_component_model(get_template(model), D))
    components =
        _built_components(get_parameter_array(container, key), D, P, get_system(model))
    U = POM.get_pwl_priced_variable(get_pwl_cost_sense(P), D, F)
    IOM.update_curve_cost!(container, U, components, F) do c
        return POM.curve_cost(container, c, U, F)
    end
    return
end

function _rewrite_curve_costs!(
    container::OptimizationContainer,
    key::ParameterKey{P, IOM.ComponentPairKey{D, S}},
    model::IOM.AbstractOptimizationModel,
) where {P <: AbstractPiecewiseLinearSlopeParameter, D <: PSY.Component, S <: PSY.Service}
    system = get_system(model)
    service = PSY.get_component(S, system, key.meta)
    devices = _built_components(get_parameter_array(container, key), D, P, system)
    IOM.update_curve_cost!(
        container, ActivePowerReserveVariable, devices, service) do d
        return POM.reserve_offer_cost(container, service, d)
    end
    return
end

_rewrite_variant_costs!(::OptimizationContainer, ::DeviceModel, ::PSY.System) = nothing

function _rewrite_variant_costs!(
    container::OptimizationContainer,
    ::DeviceModel{T, D},
    system::PSY.System,
) where {T <: PSY.Device, D <: AbstractDeviceFormulation}
    if has_container_key(container, StartupCostParameter, T)
        devices = _built_components(container, T, StartupCostParameter, system)
        for U in _cost_variable_types(container, StartupCostParameter, T)
            POM.add_start_up_cost!(container, U, devices, D)
        end
    end
    if has_container_key(container, ShutdownCostParameter, T)
        devices = _built_components(container, T, ShutdownCostParameter, system)
        for U in _cost_variable_types(container, ShutdownCostParameter, T)
            POM.add_shut_down_cost!(container, U, devices, D)
        end
    end
    # A device can have both cost at min parameters; write its OnVariable term once.
    on_devices = T[]
    for P in (IncrementalCostAtMinParameter, DecrementalCostAtMinParameter)
        has_container_key(container, P, T) || continue
        append!(
            on_devices,
            _built_components(container, T, P, system),
        )
    end
    unique!(on_devices)
    if !isempty(on_devices) && has_container_key(container, OnVariable, T)
        POM.add_proportional_cost!(container, OnVariable, on_devices, D)
    end
    if has_container_key(container, FuelCostParameter, T)
        devices = _built_components(container, T, FuelCostParameter, system)
        IOM.add_linear_cost!(
            Returns(IOM.ParameterRate(FuelCostParameter, 1.0)), container,
            FuelConsumptionExpression, devices, D, FuelCostExpression)
    end
    return
end

# The components of the rows of a parameter. The build made rows only for components with the
# series; availability can change since. The array argument is a function barrier.
_built_components(
    container::OptimizationContainer,
    ::Type{D},
    ::Type{T},
    system::PSY.System,
) where {D, T} =
    _built_components(get_parameter_array(container, T, D), D, T, system)

function _built_components(
    parameter_array,
    ::Type{D},
    ::Type{T},
    system::PSY.System,
) where {D, T}
    return D[_built_component(D, T, name, system) for name in axes(parameter_array, 1)]
end

function _built_component(
    ::Type{D},
    ::Type{T},
    name::String,
    system::PSY.System,
) where {D, T}
    component = PSY.get_component(D, system, name)
    isnothing(component) && error(
        "Component $(D) named '$(name)' is no longer in the system; " *
        "cannot update parameter $(T)",
    )
    return component
end

_cost_variable_types(container::OptimizationContainer, ::Type{P}, ::Type{T}) where {P, T} =
    IOM.get_variable_types(get_parameter_attributes(container, ParameterKey(P, T)))
