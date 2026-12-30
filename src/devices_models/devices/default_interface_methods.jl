########################### Interfaces ########################################################
get_variable_key(variabletype, d) = error("Not Implemented")

get_variable_binary(pv, t::Type{<:PSY.Component}, _) =
    error("`get_variable_binary` must be implemented for $pv and $t")

get_variable_warm_start_value(_, ::PSY.Component, __) = nothing

get_variable_lower_bound(_, ::PSY.Component, __) = nothing

get_variable_upper_bound(_, ::PSY.Component, __) = nothing

#! format: off
get_multiplier_value(::StartupCostParameter, d::PSY.Device, ::AbstractDeviceFormulation) = 1.0
get_multiplier_value(::ShutdownCostParameter, d::PSY.Device, ::AbstractDeviceFormulation) = 1.0
get_multiplier_value(::AbstractCostAtMinParameter, d::PSY.Device, ::AbstractDeviceFormulation) = 1.0
get_multiplier_value(::AbstractPiecewiseLinearSlopeParameter, d::PSY.Device, ::AbstractDeviceFormulation) = 1.0
get_multiplier_value(::AbstractPiecewiseLinearBreakpointParameter, d::PSY.Device, ::AbstractDeviceFormulation) = 1.0
#! format: on

"""
Return the component- and formulation-specific scaling multiplier applied to raw parameter
values for parameter `x`, component `y`, and formulation `z` (for example, `1.0` for
dimensionless flags or rated active power for normalized profiles). Throws an error if no
specialized method is defined.
"""
get_multiplier_value(x, y::PSY.Component, z) =
    error(
        "Unable to get multiplier for parameter $x, device $(IS.summary(y)), formulation $z",
    )

"""
    construct_device!(container, sys, stage, model, network_model)

Build optimization arguments or model equations for a `(DeviceModel, NetworkModel)` pair.

Construction runs in two stages:
- `ArgumentConstructStage`: register variables, parameters, and expression contributions.
- `ModelConstructStage`: add constraints, objective terms, and dual containers.

When extending a concrete formulation, delegate to the parent abstract formulation's method
via `Core.invoke` to preserve built-in behavior without infinite recursion. Inspect built-in
implementations in `src/devices_models/device_constructors/` or via
`methods(PSI.construct_device!)` and `@which`.
"""
function construct_device! end

"""
    add_constraints!(container, ::Type{<:ConstraintType}, ...)

Allocate and populate constraint containers in `container` for a given constraint type,
variable/parameter types, devices, device model, and network model.

Typical implementations allocate a container with [`add_constraints_container!`](@ref) and
store anonymous `JuMP.@constraint` references indexed by device name and time step. Inspect
built-in implementations in `src/devices_models/devices/` and
`src/devices_models/devices/common/`.
"""
function add_constraints! end

"""
    get_default_time_series_names(::Type{<:PSY.Component}, ::Type{<:AbstractDeviceFormulation})

Return the default `Dict{Type{<:ParameterType}, String}` mapping parameter types to
component time-series names for a `(ComponentType, FormulationType)` pair.

When exposing an opt-in custom parameter, merge into the returned dictionary rather than
replacing the default method globally. Inspect built-in implementations in
`src/devices_models/devices/*.jl` and `src/services_models/*.jl`.
"""
function get_default_time_series_names end

get_expression_type_for_reserve(_, y::Type{<:PSY.Component}, z) =
    error("`get_expression_type_for_reserve` must be implemented for $y and $z")

get_initial_conditions_device_model(
    ::OperationModel,
    ::DeviceModel{T, D},
) where {T <: PSY.Device, D <: AbstractDeviceFormulation} =
    error("`get_initial_conditions_device_model` must be implemented for $T and $D")

requires_initialization(::AbstractDeviceFormulation) = false

does_subcomponent_exist(T::PSY.Component, S::Type{<:PSY.Component}) =
    error("`does_subcomponent_exist` must be implemented for $T and subcomponent type $S")

_get_initial_condition_type(
    X::Type{<:ConstraintType},
    Y::Type{<:PSY.Component},
    Z::Type{<:AbstractDeviceFormulation},
) = error("`_get_initial_condition_type` must be implemented for $X , $Y and $Z")

get_initial_conditions_device_model(
    ::OperationModel,
    model::DeviceModel{T, FixedOutput},
) where {T <: PSY.Device} = model

get_default_on_variable(component::T) where {T <: PSY.Component} = OnVariable()
get_default_on_parameter(component::T) where {T <: PSY.Component} = OnStatusParameter()
