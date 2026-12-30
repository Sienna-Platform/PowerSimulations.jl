abstract type ParameterAttributes end

struct NoAttributes end

struct TimeSeriesAttributes{T <: PSY.TimeSeriesData} <: ParameterAttributes
    name::String
    multiplier_id::Base.RefValue{Int}
    component_name_to_ts_uuid::Dict{String, String}
    subsystem::Base.RefValue{String}
end

function TimeSeriesAttributes(
    ::Type{T},
    name::String,
    multiplier_id::Int = 1,
    component_name_to_ts_uuid = Dict{String, String}(),
) where {T <: PSY.TimeSeriesData}
    return TimeSeriesAttributes{T}(
        name,
        Base.RefValue{Int}(multiplier_id),
        component_name_to_ts_uuid,
        Base.RefValue{String}(""),
    )
end

get_time_series_type(::TimeSeriesAttributes{T}) where {T <: PSY.TimeSeriesData} = T
get_time_series_name(attr::TimeSeriesAttributes) = attr.name
get_time_series_multiplier_id(attr::TimeSeriesAttributes) = attr.multiplier_id[]

get_subsystem(attr::TimeSeriesAttributes) = attr.subsystem[]
function set_subsystem!(attr::TimeSeriesAttributes, val::String)
    attr.subsystem[] = val
    return
end
set_subsystem!(::TimeSeriesAttributes, ::Nothing) = nothing

function add_component_name!(attr::TimeSeriesAttributes, name::String, uuid::String)
    if haskey(attr.component_name_to_ts_uuid, name)
        throw(ArgumentError("$name is already stored"))
    end

    attr.component_name_to_ts_uuid[name] = uuid
    return
end

get_component_names(attr::TimeSeriesAttributes) = keys(attr.component_name_to_ts_uuid)
function _get_ts_uuid(attr::TimeSeriesAttributes, name::String)
    if !haskey(attr.component_name_to_ts_uuid, name)
        throw(
            ArgumentError(
                "No time series UUID found for in attributes for component $name: available names are $(keys(attr.component_name_to_ts_uuid))",
            ),
        )
    end
    return attr.component_name_to_ts_uuid[name]
end

struct VariableValueAttributes{T <: OptimizationContainerKey} <: ParameterAttributes
    attribute_key::T
    affected_keys::Set
end

function VariableValueAttributes(key::T) where {T <: OptimizationContainerKey}
    return VariableValueAttributes{T}(key, Set())
end

get_attribute_key(attr::VariableValueAttributes) = attr.attribute_key

struct CostFunctionAttributes{T} <: ParameterAttributes
    variable_types::Tuple{Vararg{Type}}
    sos_status::SOSStatusVariable
    uses_compact_power::Bool
end

get_sos_status(attr::CostFunctionAttributes) = attr.sos_status
get_variable_types(attr::CostFunctionAttributes) = attr.variable_types
get_uses_compact_power(attr::CostFunctionAttributes) = attr.uses_compact_power

struct EventParametersAttributes{T <: PSY.Outage, U <: ParameterType} <: ParameterAttributes
    affected_devices::Vector{<:PSY.Component}
end

function get_param_type(
    ::EventParametersAttributes{T, U},
) where {T <: PSY.Outage, U <: ParameterType}
    return U
end

struct ParameterContainer{T <: AbstractArray, U <: AbstractArray}
    attributes::ParameterAttributes
    parameter_array::T
    multiplier_array::U
end

function ParameterContainer(parameter_array, multiplier_array)
    return ParameterContainer(NoAttributes(), parameter_array, multiplier_array)
end

function calculate_parameter_values(container::ParameterContainer)
    return calculate_parameter_values(
        container.attributes,
        container.parameter_array,
        container.multiplier_array,
    )
end

function calculate_parameter_values(
    attributes::ParameterAttributes,
    param_array::DenseAxisArray,
    multiplier_array::DenseAxisArray,
)
    return get_parameter_values(attributes, param_array, multiplier_array) .*
           multiplier_array
end

function calculate_parameter_values(
    ::ParameterAttributes,
    param_array::SparseAxisArray,
    multiplier_array::SparseAxisArray,
)
    p_array = jump_value.(to_matrix(param_array))
    m_array = to_matrix(multiplier_array)
    return p_array .* m_array
end

"""
Return the `JuMP` parameter references for `column` (typically a component name) across
time steps.

Time-series parameter containers can share UUID-backed rows across components that point to
the same underlying time series, so direct indexing into `container.parameter_array` by
component name fails. Using `get_parameter_column_refs` resolves the correct row and
preserves `JuMP` parameter references so recurrent simulation updates modify constraint
right-hand sides in place.
"""
function get_parameter_column_refs(container::ParameterContainer, column::AbstractString)
    return get_parameter_column_refs(
        container.attributes,
        container.parameter_array,
        column,
    )
end

function get_parameter_column_refs(::ParameterAttributes, param_array, column)
    return param_array
end

function get_parameter_column_refs(
    attributes::TimeSeriesAttributes{T},
    param_array::DenseAxisArray,
    column,
) where {T <: PSY.TimeSeriesData}
    expand_ixs((_get_ts_uuid(attributes, column),), param_array)
    return param_array[expand_ixs((_get_ts_uuid(attributes, column),), param_array)...]
end

function get_parameter_column_values(container::ParameterContainer, column::AbstractString)
    return jump_value.(get_parameter_column_refs(container, column))
end

function get_parameter_values(container::ParameterContainer)
    return get_parameter_values(
        container.attributes,
        container.parameter_array,
        container.multiplier_array,
    )
end

# TODO: SparseAxisArray versions of these functions

function get_parameter_values(
    ::ParameterAttributes,
    param_array::DenseAxisArray,
    multiplier_array::DenseAxisArray,
)
    return (.*).(jump_value.(param_array), multiplier_array)
end

function get_parameter_values(
    attr::EventParametersAttributes,
    param_array::DenseAxisArray,
    multiplier_array::DenseAxisArray,
)
    return jump_value.(param_array)
end

function get_parameter_values(
    attributes::TimeSeriesAttributes{T},
    param_array::DenseAxisArray,
    multiplier_array::DenseAxisArray,
) where {T <: PSY.TimeSeriesData}
    exploded_param_array = DenseAxisArray{Float64}(undef, axes(multiplier_array)...)
    for name in axes(multiplier_array)[1]
        param_col = param_array[_get_ts_uuid(attributes, name), axes(param_array)[2:end]...]
        device_axes = axes(multiplier_array)[2:end]
        exploded_param_array[name, device_axes...] = jump_value.(param_col)
    end

    return exploded_param_array
end

get_parameter_array(c::ParameterContainer) = c.parameter_array
# Underlying dense storage of the parameter array. `parent` on a JuMP `DenseAxisArray`
# returns the array itself, so reach for `.data` directly to bypass the axis-keyed lookup.
get_parameter_array_data(c::ParameterContainer) = get_parameter_array(c).data
get_multiplier_array(c::ParameterContainer) = c.multiplier_array
# Same shortcut for the multiplier array — used by the integer-indexed fast path.
get_multiplier_array_data(c::ParameterContainer) = get_multiplier_array(c).data
get_attributes(c::ParameterContainer) = c.attributes
Base.length(c::ParameterContainer) = length(c.parameter_array)
Base.size(c::ParameterContainer) = size(c.parameter_array)

function get_column_names(key::ParameterKey, c::ParameterContainer)
    return get_column_names_from_axis_array(key, get_multiplier_array(c))
end

const ValidDataParamEltypes = Union{Float64, Tuple{Vararg{Float64}}}
function _set_parameter!(
    array::AbstractArray{T},
    ::JuMP.Model,
    value::Union{T, AbstractVector{T}},
    ixs::Tuple,
) where {T <: ValidDataParamEltypes}
    assign_maybe_broadcast!(array, value, ixs)
    return
end

function _set_parameter!(
    array::AbstractArray{JuMP.VariableRef},
    model::JuMP.Model,
    value::Union{T, AbstractVector{T}},
    ixs::Tuple,
) where {T <: ValidDataParamEltypes}
    assign_maybe_broadcast!(array, add_jump_parameter.(Ref(model), value), ixs)
    return
end

function _set_parameter!(
    array::SparseAxisArray{Union{Nothing, JuMP.VariableRef}},
    model::JuMP.Model,
    value::Union{T, AbstractVector{T}},
    ixs::Tuple,
) where {T <: ValidDataParamEltypes}
    assign_maybe_broadcast!(array, add_jump_parameter.(Ref(model), value), ixs)
    return
end

function set_multiplier!(container::ParameterContainer, multiplier::Float64, ixs...)
    assign_maybe_broadcast!(get_multiplier_array(container), multiplier, ixs)
    return
end

function set_parameter!(
    container::ParameterContainer,
    jump_model::JuMP.Model,
    parameter::Union{ValidDataParamEltypes, AbstractVector{<:ValidDataParamEltypes}},
    ixs...,
)
    param_array = get_parameter_array(container)
    _set_parameter!(param_array, jump_model, parameter, ixs)
    return
end

# Overload for when a JuMP parameter VariableRef is passed directly (recurrent-solve
# path where a parallel branch type reuses the VariableRef created by the first type).
function set_parameter!(
    container::ParameterContainer,
    ::JuMP.Model,
    parameter::JuMP.VariableRef,
    ixs...,
)
    assign_maybe_broadcast!(get_parameter_array(container), parameter, ixs)
    return
end

# Fast-path setters that skip DenseAxisArray's string-keyed axis lookup. Callers pass
# `get_parameter_array_data(container)` once, then write into the underlying Array
# by integer indices. The (i, t) layout matches the canonical (component, time) axis
# order produced by `add_param_container!`.
#
# 2D scalar path: covers Float64 and Tuple{Vararg{Float64}} eltypes (the latter is
# used by piecewise-cost MarketBid parameters whose storage is a Matrix of tuples).
@inline function _set_parameter_at!(
    parent_param::Array{T, 2},
    ::JuMP.Model,
    value::T,
    i::Int,
    t::Int,
) where {T <: ValidDataParamEltypes}
    parent_param[i, t] = value
    return
end

# 2D recurrent-rebuild paths: param storage is `Array{JuMP.VariableRef, 2}`. Either we
# need a fresh JuMP parameter (Float64 input) or we reuse one created by an earlier
# parallel branch type (VariableRef input).
@inline function _set_parameter_at!(
    parent_param::Array{JuMP.VariableRef, 2},
    jump_model::JuMP.Model,
    value::Float64,
    i::Int,
    t::Int,
)
    parent_param[i, t] = add_jump_parameter(jump_model, value)
    return
end

@inline function _set_parameter_at!(
    parent_param::Array{JuMP.VariableRef, 2},
    ::JuMP.Model,
    parameter::JuMP.VariableRef,
    i::Int,
    t::Int,
)
    parent_param[i, t] = parameter
    return
end

# 3D fast paths (parameter container with a middle additional axis, e.g. piecewise
# tranches). The supplied `value` is a length-(size(parent_param, 2)) vector that fills
# the middle axis at position (i, :, t). Eltype constrained to `ValidDataParamEltypes`
# so tuples-of-floats are also accepted (piecewise breakpoint storage).
@inline function _set_parameter_at!(
    parent_param::Array{T, 3},
    ::JuMP.Model,
    value::AbstractVector{<:T},
    i::Int,
    t::Int,
) where {T <: ValidDataParamEltypes}
    @views parent_param[i, :, t] .= value
    return
end

@inline function _set_parameter_at!(
    parent_param::Array{JuMP.VariableRef, 3},
    jump_model::JuMP.Model,
    value::AbstractVector{Float64},
    i::Int,
    t::Int,
)
    for k in 1:size(parent_param, 2)
        parent_param[i, k, t] = add_jump_parameter(jump_model, value[k])
    end
    return
end

# Fast-path setters for the multiplier array, mirroring `_set_parameter_at!`.
# Multipliers are always Float64-valued (or tuples-of-floats for piecewise
# parameters), so a single typed family covers every call site. Callers should
# hoist `parent_mult = get_multiplier_array_data(parameter_container)` once
# above the device loop and pass the integer device row index.

# 2D row fill: assigns `value` across the whole time slice for component `i`
# (the canonical pattern at parameter-creation time, where the multiplier is
# constant per device).
@inline function _set_multiplier_at!(
    parent_mult::Array{T, 2},
    value::T,
    i::Int,
) where {T <: ValidDataParamEltypes}
    @views parent_mult[i, :] .= value
    return
end

# 2D scalar write at a single (component, time) cell.
@inline function _set_multiplier_at!(
    parent_mult::Array{T, 2},
    value::T,
    i::Int,
    t::Int,
) where {T <: ValidDataParamEltypes}
    parent_mult[i, t] = value
    return
end

# 3D row fill: assigns `value` across all (tranche, time) for component `i`.
@inline function _set_multiplier_at!(
    parent_mult::Array{T, 3},
    value::T,
    i::Int,
) where {T <: ValidDataParamEltypes}
    @views parent_mult[i, :, :] .= value
    return
end

# 3D point write at a single (component, tranche, time) cell.
@inline function _set_multiplier_at!(
    parent_mult::Array{T, 3},
    value::T,
    i::Int,
    j::Int,
    t::Int,
) where {T <: ValidDataParamEltypes}
    parent_mult[i, j, t] = value
    return
end

# Fast-path setters for the simulation-step parameter-VALUE update path.
# Used by `_update_parameter_values!` and `_fix_parameter_value!` overloads
# where the parameter container already exists and we are pushing new values
# into it from upstream model results or time series. Caller hoists
# `parent_param = get_parameter_array_data(parameter_container)` (and an
# optional `parent_mult` / `parent_var`) above the device loop, then writes
# by integer (i, t) — bypassing DenseAxisArray's string-keyed axis lookup.
#
# For Float64-typed storage we write directly; for `JuMP.VariableRef` storage
# we update the JuMP parameter's bound via `JuMP.fix(...; force=true)`.
@inline function _set_param_value_at!(
    parent_param::Array{T, 2},
    value::T,
    i::Int,
    t::Int,
) where {T <: ValidDataParamEltypes}
    @inbounds parent_param[i, t] = value
    return
end

@inline function _set_param_value_at!(
    parent_param::Array{JuMP.VariableRef, 2},
    value::Float64,
    i::Int,
    t::Int,
)
    @inbounds JuMP.fix(parent_param[i, t], value; force = true)
    return
end

# 3D paths for piecewise-tranche updates.
@inline function _set_param_value_at!(
    parent_param::Array{T, 3},
    value::AbstractVector{<:T},
    i::Int,
    t::Int,
) where {T <: ValidDataParamEltypes}
    @inbounds @views parent_param[i, :, t] .= value
    return
end

@inline function _set_param_value_at!(
    parent_param::Array{JuMP.VariableRef, 3},
    value::AbstractVector{Float64},
    i::Int,
    t::Int,
)
    @inbounds for k in 1:size(parent_param, 2)
        JuMP.fix(parent_param[i, k, t], value[k]; force = true)
    end
    return
end

"""
Parameter to define active power time series
"""
struct ActivePowerTimeSeriesParameter <: TimeSeriesParameter end

"""
Parameter to define reactive power time series
"""
struct ReactivePowerTimeSeriesParameter <: TimeSeriesParameter end

"""
Parameter to define active power out time series
"""
struct ActivePowerOutTimeSeriesParameter <: TimeSeriesParameter end

"""
Parameter to define active power in time series
"""
struct ActivePowerInTimeSeriesParameter <: TimeSeriesParameter end

"""
Parameter to define active power in time series
"""
struct ShiftUpActivePowerTimeSeriesParameter <: TimeSeriesParameter end

"""
Parameter to define active power in time series
"""
struct ShiftDownActivePowerTimeSeriesParameter <: TimeSeriesParameter end

"""
Parameter to define requirement time series
"""
struct RequirementTimeSeriesParameter <: TimeSeriesParameter end

"""
Abstract type for time-series-driven ratings of AC branches
"""
abstract type AbstractBranchRatingTimeSeriesParameter <: TimeSeriesParameter end

"""
Parameter to define the rating time series of a branch
"""
struct BranchRatingTimeSeriesParameter <:
       AbstractBranchRatingTimeSeriesParameter end

"""
Parameter to define the rating time series of an AC branch for post-contingency condition
"""
struct PostContingencyBranchRatingTimeSeriesParameter <:
       AbstractBranchRatingTimeSeriesParameter end

"""
Parameter to define Flow From_To limit time series
"""
struct FromToFlowLimitParameter <: TimeSeriesParameter end

"""
Parameter to define Flow To_From limit time series
"""
struct ToFromFlowLimitParameter <: TimeSeriesParameter end

"""
Parameter to define Max Flow limit for interface time series
"""
struct MaxInterfaceFlowLimitParameter <: TimeSeriesParameter end

"""
Parameter to define Min Flow limit for interface time series
"""
struct MinInterfaceFlowLimitParameter <: TimeSeriesParameter end

abstract type VariableValueParameter <: RightHandSideParameter end

"""
Parameter to define variable upper bound
"""
struct UpperBoundValueParameter <: VariableValueParameter end

"""
Parameter to define variable lower bound
"""
struct LowerBoundValueParameter <: VariableValueParameter end

"""
Parameter to define unit commitment status updated from the system state
"""
struct OnStatusParameter <: VariableValueParameter end

"""
Parameter to FixValueParameter
"""
struct FixValueParameter <: VariableValueParameter end

"""
Parameter to define cost function coefficient
"""
struct CostFunctionParameter <: ObjectiveFunctionParameter end

"""
Parameter to define fuel cost time series
"""
struct FuelCostParameter <: ObjectiveFunctionParameter end

"Parameter to define startup cost time series"
struct StartupCostParameter <: ObjectiveFunctionParameter end

"Parameter to define shutdown cost time series"
struct ShutdownCostParameter <: ObjectiveFunctionParameter end

"Parameters to define the cost at the minimum available power"
abstract type AbstractCostAtMinParameter <: ObjectiveFunctionParameter end

"[`AbstractCostAtMinParameter`](@ref) for the incremental case (power source)"
struct IncrementalCostAtMinParameter <: AbstractCostAtMinParameter end

"[`AbstractCostAtMinParameter`](@ref) for the decremental case (power sink)"
struct DecrementalCostAtMinParameter <: AbstractCostAtMinParameter end

"Parameters to define the slopes of a piecewise linear cost function"
abstract type AbstractPiecewiseLinearSlopeParameter <: ObjectiveFunctionParameter end

"[`AbstractPiecewiseLinearSlopeParameter`](@ref) for the incremental case (power source)"
struct IncrementalPiecewiseLinearSlopeParameter <: AbstractPiecewiseLinearSlopeParameter end

"[`AbstractPiecewiseLinearSlopeParameter`](@ref) for the decremental case (power sink)"
struct DecrementalPiecewiseLinearSlopeParameter <: AbstractPiecewiseLinearSlopeParameter end

"Parameters to define the breakpoints of a piecewise linear function"
abstract type AbstractPiecewiseLinearBreakpointParameter <: TimeSeriesParameter end

"[`AbstractPiecewiseLinearBreakpointParameter`](@ref) for the incremental case (power source)"
struct IncrementalPiecewiseLinearBreakpointParameter <:
       AbstractPiecewiseLinearBreakpointParameter end

"[`AbstractPiecewiseLinearBreakpointParameter`](@ref) for the decremental case (power sink)"
struct DecrementalPiecewiseLinearBreakpointParameter <:
       AbstractPiecewiseLinearBreakpointParameter end

abstract type AuxVariableValueParameter <: RightHandSideParameter end

abstract type EventParameter <: ParameterType end

"""
Parameter to define component availability status updated from the system state
"""
struct AvailableStatusParameter <: EventParameter end

"""
Parameter to define active power offset during an event.
"""
struct ActivePowerOffsetParameter <: EventParameter end

"""
Parameter to define reactive power offset during an event.
"""
struct ReactivePowerOffsetParameter <: EventParameter end

"""
Parameter to record that the component changed in the availability status
"""
struct AvailableStatusChangeCountdownParameter <: EventParameter end

should_write_resulting_value(::Type{<:RightHandSideParameter}) = true
should_write_resulting_value(::Type{<:EventParameter}) = true

should_write_resulting_value(::Type{<:FuelCostParameter}) = true
should_write_resulting_value(::Type{<:ShutdownCostParameter}) = true
should_write_resulting_value(::Type{<:AbstractCostAtMinParameter}) = true
should_write_resulting_value(::Type{<:AbstractPiecewiseLinearSlopeParameter}) = true
should_write_resulting_value(::Type{<:AbstractPiecewiseLinearBreakpointParameter}) = true

convert_result_to_natural_units(::Type{BranchRatingTimeSeriesParameter}) = true
convert_result_to_natural_units(
    ::Type{PostContingencyBranchRatingTimeSeriesParameter},
) = true
convert_result_to_natural_units(::Type{ActivePowerTimeSeriesParameter}) = true
convert_result_to_natural_units(::Type{ReactivePowerTimeSeriesParameter}) = true
convert_result_to_natural_units(::Type{ActivePowerOutTimeSeriesParameter}) = true
convert_result_to_natural_units(::Type{ActivePowerInTimeSeriesParameter}) = true
convert_result_to_natural_units(::Type{RequirementTimeSeriesParameter}) = true
convert_result_to_natural_units(::Type{UpperBoundValueParameter}) = true
convert_result_to_natural_units(::Type{LowerBoundValueParameter}) = true
convert_result_to_natural_units(::Type{ShiftUpActivePowerTimeSeriesParameter}) = true
convert_result_to_natural_units(::Type{ShiftDownActivePowerTimeSeriesParameter}) = true
