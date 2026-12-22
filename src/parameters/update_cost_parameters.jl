# The update edits the objective and rows in place only if the model does not rebuild.
# A rebuilt model reads its parameter values in the next build. The old build can lack
# the terms of a new step's curves, for example a bid offered only on a later day.
# A released model has an empty JuMP model.
_edits_in_place(container::OptimizationContainer) =
    !IOM.get_rebuild_model(IOM.get_settings(container))

function _update_parameter_values!(
    parameter_array::DenseAxisArray,
    ::T,
    parameter_multiplier::JuMPFloatArray,
    attributes::CostFunctionAttributes,
    ::Type{V},
    model::Union{DecisionModel, EmulationModel},
    ::DatasetContainer{InMemoryDataset},
) where {T <: ObjectiveFunctionParameter, V <: PSY.Component}
    initial_forecast_time = get_current_time(model)
    time_steps = get_time_steps(get_optimization_container(model))
    horizon = time_steps[end]
    container = get_optimization_container(model)
    _edits_in_place(container) && is_synchronized(container) &&
        error(
            "Cannot update $(T) on a synchronized container; objective expressions would " *
            "be re-augmented and double-counted",
        )
    system = get_system(model)
    ts_type = get_default_time_series_type(container)
    # The build made rows only for components with the series; availability can change since.
    for name in axes(parameter_array, 1)
        component = PSY.get_component(V, system, name)
        isnothing(component) && error(
            "Component $(V) named '$(name)' is no longer in the system; " *
            "cannot update parameter $(T)",
        )
        op_cost = PSY.get_operation_cost(component)
        # `handle_variable_cost_parameter` is responsible for figuring out whether there is
        # actually time variance for this particular component and, if so, performing the update
        handle_variable_cost_parameter(
            T(),
            op_cost,
            component,
            name,
            parameter_array,
            parameter_multiplier,
            attributes,
            model,
            initial_forecast_time,
            horizon,
            ts_type,
        )
    end
    return
end

# POM keys a cost parameter of every reserve of type `V` into one container with an empty
# `meta`, the reserves along its first axis, so each reserve on that axis is updated in turn.
function _update_service_cost_parameter_values!(
    parameter_array::DenseAxisArray,
    ::T,
    parameter_multiplier::JuMPFloatArray,
    attributes::CostFunctionAttributes,
    ::Type{V},
    model::Union{DecisionModel, EmulationModel},
    ::DatasetContainer{InMemoryDataset},
) where {T <: ObjectiveFunctionParameter, V <: PSY.Service}
    initial_forecast_time = get_current_time(model)
    time_steps = get_time_steps(get_optimization_container(model))
    horizon = time_steps[end]
    container = get_optimization_container(model)
    _edits_in_place(container) && is_synchronized(container) &&
        error(
            "Cannot update $(T) on a synchronized container; objective expressions would " *
            "be re-augmented and double-counted",
        )
    system = get_system(model)
    ts_type = get_default_time_series_type(container)
    for service_name in axes(parameter_array, 1)
        service = PSY.get_component(V, system, service_name)
        isnothing(service) && error(
            "Service $(V) named '$(service_name)' is no longer in the system; " *
            "cannot update parameter $(T)",
        )
        handle_variable_cost_parameter(
            T(),
            service,
            service_name,
            parameter_array,
            parameter_multiplier,
            attributes,
            model,
            initial_forecast_time,
            horizon,
            ts_type,
        )
    end
    return
end

# Only PSY.OfferCurveCost has time-series startup, shutdown and cost-at-minimum parameters.
# For every other OperationalCost, these parameters have no update. The PWL parameters have
# no fallback, because a plain time series CostCurve also uses them.
handle_variable_cost_parameter(
    ::Union{StartupCostParameter, ShutdownCostParameter, AbstractCostAtMinParameter},
    ::PSY.OperationalCost, args...) = nothing
handle_variable_cost_parameter(::FuelCostParameter, ::PSY.OperationalCost, args...) =
    nothing

# Slope and breakpoint parameters share the same raw time series; the slope's resolved value
# is an objective term, the breakpoint's re-parametrizes the block-width constraint's RHS.
const _AnyPiecewiseLinearParameter =
    Union{AbstractPiecewiseLinearSlopeParameter, AbstractPiecewiseLinearBreakpointParameter}

# Pad a shorter curve with zero-width, zero-slope blocks, so no block keeps an older curve's width.
_n_blocks(::AbstractPiecewiseLinearSlopeParameter, additional_axes) =
    length(only(additional_axes))
_n_blocks(::AbstractPiecewiseLinearBreakpointParameter, additional_axes) =
    length(only(additional_axes)) - 1

function _pad_to_blocks(value::PSY.PiecewiseStepData, n_blocks::Int)
    x_coords = PSY.get_x_coords(value)
    y_coords = PSY.get_y_coords(value)
    n_pad = n_blocks - length(y_coords)
    n_pad == 0 && return value
    n_pad > 0 || error(
        "PiecewiseStepData has $(length(y_coords)) segments, more than the $(n_blocks) " *
        "blocks the model was built with",
    )
    return PSY.PiecewiseStepData(
        vcat(x_coords, fill(last(x_coords), n_pad)),
        vcat(y_coords, zeros(n_pad)),
    )
end

"""
Container that an in-place update writes: the block variables for a slope, the block width
rows for a breakpoint. `sense` gives the key, as in the build step `add_pwl_cost_step!`.
"""
function _pwl_update_target(
    ::AbstractPiecewiseLinearSlopeParameter,
    sense::IOM.AbstractPiecewiseLinearCostSense,
    container::OptimizationContainer,
    ::Type{T},
) where {T <: PSY.Component}
    return get_variable(container, get_block_variable(sense), T)
end

function _pwl_update_target(
    ::AbstractPiecewiseLinearBreakpointParameter,
    sense::IOM.AbstractPiecewiseLinearCostSense,
    container::OptimizationContainer,
    ::Type{T},
) where {T <: PSY.Component}
    return get_constraint(
        container, get_block_width_constraint(get_block_constraint(sense)), T)
end

# Set the RHS of each block width row from the updated breakpoints.
function _update_pwl_width_constraint!(
    width_container::SparseAxisArray{JuMP.ConstraintRef},
    sense::IOM.AbstractPiecewiseLinearCostSense,
    component_name::String,
    time_period::Int,
    breakpoints::Vector{Float64},
)
    for ix in 1:(length(breakpoints) - 1)
        JuMP.set_normalized_rhs(
            width_container[get_pwl_block_key(sense, component_name, ix, time_period)],
            breakpoints[ix + 1] - breakpoints[ix],
        )
    end
    return
end

# Breakpoints re-parametrize the block-width constraint's RHS in place; no objective term changes.
function update_variable_cost!(
    ::P,
    sense::IOM.AbstractPiecewiseLinearCostSense,
    container::OptimizationContainer,
    width_container::SparseAxisArray{JuMP.ConstraintRef},
    function_data::PSY.PiecewiseStepData,
    component::PSY.Component,
    time_period::Int,
    power_units::IS.AbstractUnitSystem,
) where {P <: AbstractPiecewiseLinearBreakpointParameter}
    converted_data =
        _converted_piecewise_data(container, function_data, component, power_units)
    _update_pwl_width_constraint!(
        width_container,
        sense,
        PSY.get_name(component),
        time_period,
        PSY.get_x_coords(converted_data),
    )
    return
end

function _converted_piecewise_data(
    container::OptimizationContainer,
    function_data::PSY.PiecewiseStepData,
    component::PSY.Component,
    power_units::IS.AbstractUnitSystem,
)
    return get_piecewise_curve_per_system_unit(
        function_data,
        POM.units_scaling_multiplier(container, component, power_units),
    )
end

_update_pwl_offsets!(::AbstractPiecewiseLinearSlopeParameter, args...) = nothing

"""
Move the offsets of the link rows to the new first breakpoints. POM gives the anchor points
and the offset multipliers that the build used. `IOM.update_pwl_offset!` has the offset
math of the build in `IOM.add_pwl_cost_term!`.
"""
function _update_pwl_offsets!(
    ::P,
    container::OptimizationContainer,
    component::T,
    raw_values::AbstractVector{PSY.PiecewiseStepData},
    power_units::IS.AbstractUnitSystem,
    ::Type{D},
) where {
    P <: AbstractPiecewiseLinearBreakpointParameter,
    T <: PSY.Component,
    D <: AbstractDeviceFormulation,
}
    sense = get_pwl_cost_sense(P)
    U = POM.get_pwl_priced_variable(sense, T, D)
    rows = get_constraint(container, get_block_constraint(sense), T)
    _update_pwl_offset_rows!(
        sense,
        container,
        rows,
        component,
        U,
        D,
        raw_values,
        power_units,
        get_pwl_anchor_points(container, component, U),
        get_pwl_offset_multipliers(container, component, U, D),
    )
    return
end

# Each new window's curve must start at the anchor point, as in the build.
function _validate_pwl_window_step(
    component::T,
    ::Type{U},
    ::Type{D},
    converted::PSY.PiecewiseStepData,
    anchor_point::Float64,
    t::Int,
) where {T <: PSY.Component, U <: VariableType, D <: AbstractDeviceFormulation}
    breakpoints = PSY.get_x_coords(converted)
    IOM.has_pwl_offset(T, U, D) ||
        IOM.validate_pwl_breakpoints_data(breakpoints, anchor_point) ||
        throw(
            ArgumentError(
                "The cost curve of $(summary(component)) with $(nameof(D)) starts at " *
                "$(first(breakpoints)). It must start at $(anchor_point) " *
                "(system base per unit, time step $t).",
            ),
        )
    return
end

# Function barrier: the link rows and the offset multipliers come from container lookups.
function _update_pwl_offset_rows!(
    sense::IOM.AbstractPiecewiseLinearCostSense,
    container::OptimizationContainer,
    rows::JuMPConstraintArray,
    component::PSY.Component,
    ::Type{U},
    ::Type{D},
    raw_values::AbstractVector{PSY.PiecewiseStepData},
    power_units::IS.AbstractUnitSystem,
    anchor_points::Vector{Float64},
    offset_multipliers::Vector{M},
) where {U <: VariableType, D <: AbstractDeviceFormulation, M <: JuMPOrFloat}
    component_name = PSY.get_name(component)
    for (t, value::PSY.PiecewiseStepData) in enumerate(raw_values)
        converted = _converted_piecewise_data(container, value, component, power_units)
        _validate_pwl_window_step(component, U, D, converted, anchor_points[t], t)
        IOM.update_pwl_offset!(
            rows[get_pwl_link_key(sense, component_name, t)...],
            first(PSY.get_x_coords(converted)),
            anchor_points[t],
            offset_multipliers[t],
        )
    end
    return
end

_maybe_tuple(::StartupCostParameter, value) = Tuple(value)
_maybe_tuple(::ShutdownCostParameter, value) = value
_maybe_tuple(::AbstractCostAtMinParameter, value) = value

# Time-series key backing a parameter's raw cost-object field, and the time-series name
# resolved from it. Mirrors POM's build-time `_get_time_series_name` /
# `_device_offer_curve_ts_key` (PowerOperationsModels.jl/src/common_models/add_parameters.jl).
_cost_ts_key(
    ::T,
    op_cost::PSY.OfferCurveCost,
) where {T <: Union{StartupCostParameter, AbstractCostAtMinParameter}} =
    get_parameter_field(T, op_cost)
_cost_ts_key(::T, op_cost::PSY.OfferCurveCost) where {T <: ShutdownCostParameter} =
    IS.get_time_series_key(get_parameter_field(T, op_cost))
_cost_ts_key(::T, op_cost::PSY.OperationalCost) where {T <: _AnyPiecewiseLinearParameter} =
    IS.get_time_series_key(PSY.get_value_curve(get_parameter_field(T, op_cost)))

# A key carries only its store-minted association id; the name lives in the catalog.
_ts_name_from_key(owner::PSY.Component, key::IS.TimeSeriesKey) =
    IS.get_name(IS.get_time_series_metadata(owner, key))

_cost_ts_name(param, owner, op_cost::PSY.OperationalCost) =
    _ts_name_from_key(owner, _cost_ts_key(param, op_cost))

function handle_variable_cost_parameter(
    param::T,
    op_cost::PSY.OfferCurveCost,
    component,
    name,
    parameter_array,
    parameter_multiplier,
    attributes,
    model::Union{DecisionModel, EmulationModel},
    initial_forecast_time,
    horizon,
    ts_type,
) where {
    T <: Union{StartupCostParameter, ShutdownCostParameter, AbstractCostAtMinParameter},
}
    is_time_variant(get_parameter_field(T, op_cost)) || return
    ts_name = _cost_ts_name(param, component, op_cost)
    raw_values = _reader_window(
        model,
        ts_type,
        component,
        ts_name,
        initial_forecast_time,
        horizon;
        interval = get_interval(get_settings(model)),
    )
    _update_scalar_cost_values!(param, raw_values, parameter_array, name)
    return
end

# Function barrier: `raw_values` comes back from the reader abstractly typed, so the per-step
# loop is specialized here on its concrete runtime element type.
function _update_scalar_cost_values!(
    param::T,
    raw_values,
    parameter_array,
    name,
) where {
    T <: Union{StartupCostParameter, ShutdownCostParameter, AbstractCostAtMinParameter},
}
    additional_axes = lookup_additional_axes(parameter_array)
    for (t, raw_value) in enumerate(raw_values)
        value = unwrap_for_param(param, raw_value, additional_axes)
        _set_param_value!(parameter_array, _maybe_tuple(param, value), name, t)
    end
    return
end

# The build checks only the first window, and a rebuild reuses the updated values unchecked.
# Slopes and breakpoints share one series, so only the breakpoint update checks it.
_validate_window_curvature(::AbstractPiecewiseLinearSlopeParameter, args...) = nothing

function _validate_window_curvature(
    ::P,
    component::PSY.Component,
    raw_values::AbstractVector{PSY.PiecewiseStepData},
) where {P <: AbstractPiecewiseLinearBreakpointParameter}
    POM._validate_pwl_cost_series(get_pwl_cost_sense(P), component, raw_values)
    return
end

function handle_variable_cost_parameter(
    param::T,
    op_cost::PSY.OperationalCost,
    component,
    name,
    parameter_array,
    parameter_multiplier,
    attributes,
    model::Union{DecisionModel, EmulationModel},
    initial_forecast_time,
    horizon,
    ts_type,
) where {T <: _AnyPiecewiseLinearParameter}
    offer_curve = get_parameter_field(T, op_cost)
    is_time_variant(offer_curve) || return
    container = get_optimization_container(model)
    ts_name = _cost_ts_name(param, component, op_cost)
    power_units = IS.get_power_units(offer_curve)
    formulation = IOM.get_formulation(get_model(get_template(model), typeof(component)))
    raw_values = _reader_window(
        model,
        ts_type,
        component,
        ts_name,
        initial_forecast_time,
        horizon;
        interval = get_interval(get_settings(model)),
    )
    _validate_window_curvature(param, component, raw_values)
    _update_piecewise_cost_values!(
        param,
        get_pwl_cost_sense(T),
        container,
        raw_values,
        parameter_array,
        component,
        name,
        power_units,
    )
    _edits_in_place(container) || return
    _update_pwl_offsets!(
        param,
        container,
        component,
        raw_values,
        power_units,
        formulation,
    )
    return
end

function handle_variable_cost_parameter(
    param::T,
    component::PSY.AbstractReserve,
    name,
    parameter_array,
    parameter_multiplier,
    attributes,
    model::Union{DecisionModel, EmulationModel},
    initial_forecast_time,
    horizon,
    ts_type,
) where {T <: _AnyPiecewiseLinearParameter}
    offer_curve = PSY.get_variable(component)
    is_time_variant(offer_curve) || return
    container = get_optimization_container(model)
    ts_key = IS.get_time_series_key(PSY.get_value_curve(offer_curve))
    ts_name = _ts_name_from_key(component, ts_key)
    power_units = IS.get_power_units(offer_curve)
    raw_values = _reader_window(
        model,
        ts_type,
        component,
        ts_name,
        initial_forecast_time,
        horizon;
        interval = get_interval(get_settings(model)),
    )
    _validate_window_curvature(param, component, raw_values)
    _update_piecewise_cost_values!(
        param,
        get_pwl_cost_sense(T),
        container,
        raw_values,
        parameter_array,
        component,
        name,
        power_units,
    )
    _edits_in_place(container) || return
    _validate_reserve_curve_starts(param, container, component, raw_values, power_units)
    return
end

# Per-device reserve offers: POM keys them by the device-service pair and the service name,
# one row per offering device of `D`.
function IOM.update_container_parameter_values!(
    optimization_container::OptimizationContainer,
    model::IOM.AbstractOptimizationModel,
    key::ParameterKey{T, IOM.ComponentPairKey{D, S}},
    ::DatasetContainer{InMemoryDataset},
) where {T <: _AnyPiecewiseLinearParameter, D <: PSY.Component, S <: PSY.Service}
    parameter_array = get_parameter_array(optimization_container, key)
    _update_reserve_offer_values!(parameter_array, T(), D, key.meta, model)
    return
end

function _update_reserve_offer_values!(
    parameter_array::DenseAxisArray,
    param::T,
    ::Type{D},
    service_name::String,
    model::DecisionModel,
) where {T <: _AnyPiecewiseLinearParameter, D <: PSY.Component}
    container = get_optimization_container(model)
    _edits_in_place(container) && is_synchronized(container) &&
        error(
            "Cannot update $(T) on a synchronized container; objective expressions would " *
            "be re-augmented and double-counted",
        )
    initial_forecast_time = get_current_time(model)
    horizon = get_time_steps(container)[end]
    system = get_system(model)
    sense = POM.ReserveOffer(service_name)
    for name in axes(parameter_array, 1)
        device = PSY.get_component(D, system, name)
        isnothing(device) && error(
            "Component $(D) named '$(name)' is no longer in the system; " *
            "cannot update parameter $(T)",
        )
        raw_values = get_time_series_values!(
            POM._reserve_offer_ts_type(PSY.get_operation_cost(device)),
            model,
            device,
            service_name,
            initial_forecast_time,
            horizon;
            interval = get_interval(get_settings(model)),
        )
        _validate_reserve_offer_curves(param, sense, device, raw_values)
        # `set_service_bid!` stores every reserve offer in natural units.
        _update_piecewise_cost_values!(param, sense, container, raw_values,
            parameter_array, device, name, IS.NaturalUnit())
    end
    return
end

# The build checks only the first window, and a rebuild reuses these values unchecked.
_validate_reserve_offer_curves(::AbstractPiecewiseLinearSlopeParameter, args...) = nothing

function _validate_reserve_offer_curves(
    ::AbstractPiecewiseLinearBreakpointParameter,
    sense::POM.ReserveOffer,
    device::PSY.Component,
    raw_values::AbstractVector{PSY.PiecewiseStepData},
)
    for (t, value) in enumerate(raw_values)
        IOM.validate_pwl_cost_data(sense, value) || throw(
            ArgumentError(
                "Reserve offer curve of $(nameof(typeof(device))) $(PSY.get_name(device)) " *
                "for $(sense.service_name) is non-convex at time step $t",
            ),
        )
    end
    return
end

_validate_reserve_curve_starts(::AbstractPiecewiseLinearSlopeParameter, args...) = nothing

# The build checks only the first window. A demand curve has no offset, so it starts at 0.
function _validate_reserve_curve_starts(
    ::AbstractPiecewiseLinearBreakpointParameter,
    container::OptimizationContainer,
    component::PSY.AbstractReserve,
    raw_values::AbstractVector{PSY.PiecewiseStepData},
    power_units::IS.AbstractUnitSystem,
)
    for (t, value) in enumerate(raw_values)
        converted = _converted_piecewise_data(container, value, component, power_units)
        breakpoints = PSY.get_x_coords(converted)
        IOM.validate_pwl_breakpoints_data(breakpoints, 0.0) ||
            throw(
                ArgumentError(
                    "The cost curve of $(summary(component)) starts at " *
                    "$(first(breakpoints)). It must start at 0.0 " *
                    "(system base per unit, time step $t).",
                ),
            )
    end
    return
end

# Function barrier, as in `_update_scalar_cost_values!`.
function _update_piecewise_cost_values!(
    param::T,
    sense::IOM.AbstractPiecewiseLinearCostSense,
    container::OptimizationContainer,
    raw_values,
    parameter_array,
    component,
    name,
    power_units::IS.AbstractUnitSystem,
) where {T <: _AnyPiecewiseLinearParameter}
    additional_axes = lookup_additional_axes(parameter_array)
    n_blocks = _n_blocks(param, additional_axes)
    for (t, value::PSY.PiecewiseStepData) in enumerate(raw_values)
        unwrapped_value = unwrap_for_param(T(), value, additional_axes)
        _set_param_value!(parameter_array, unwrapped_value, name, t)
    end
    _edits_in_place(container) || return
    _update_piecewise_cost_rows!(
        param,
        sense,
        container,
        _pwl_update_target(param, sense, container, typeof(component)),
        raw_values,
        n_blocks,
        component,
        power_units,
    )
    return
end

# Function barrier: the target comes from a container lookup, once for each component.
function _update_piecewise_cost_rows!(
    param::_AnyPiecewiseLinearParameter,
    sense::IOM.AbstractPiecewiseLinearCostSense,
    container::OptimizationContainer,
    target::SparseAxisArray,
    raw_values,
    n_blocks::Int,
    component::PSY.Component,
    power_units::IS.AbstractUnitSystem,
)
    for (t, value::PSY.PiecewiseStepData) in enumerate(raw_values)
        update_variable_cost!(
            param,
            sense,
            container,
            target,
            _pad_to_blocks(value, n_blocks),
            component,
            t,
            power_units,
        )
    end
    return
end

# An `EnergyInputCurve`'s time-varying fuel cost lives in `energy_input_cost_time_series` (mutually
# exclusive with the fixed `energy_input_cost` field); a plain `CostCurve` has no fuel cost at all.
_has_time_variant_fuel_cost(energy_input_curve::PSY.EnergyInputCurve) =
    is_time_variant(PSY.get_energy_input_cost_time_series(energy_input_curve))
_has_time_variant_fuel_cost(::PSY.CostCurve) = false
_has_time_variant_fuel_cost(cost::PSY.ThermalGenerationCost) =
    _has_time_variant_fuel_cost(PSY.get_variable_operation_cost(cost))
_has_time_variant_fuel_cost(::PSY.OperationalCost) = false

function handle_variable_cost_parameter(
    ::FuelCostParameter,
    op_cost::PSY.ThermalGenerationCost,
    component,
    name,
    parameter_array,
    parameter_multiplier,
    attributes,
    model::Union{DecisionModel, EmulationModel},
    initial_forecast_time,
    horizon,
    ts_type,
)
    energy_input_curve = PSY.get_variable_operation_cost(op_cost)
    _has_time_variant_fuel_cost(energy_input_curve) || return
    # No formulation sets uses_compact_power=true on a FuelCostParameter's attributes today;
    # error loudly rather than silently resolving to an undefined conversion if that changes.
    IOM.get_uses_compact_power(attributes) && error(
        "Compact-power fuel cost conversion is not implemented for $(name); " *
        "no current formulation sets uses_compact_power=true for FuelCostParameter.",
    )
    device_model = get_model(get_template(model), typeof(component))
    ts_name = IOM.get_time_series_names(device_model)[FuelCostParameter]
    raw_values = _reader_window(
        model,
        ts_type,
        component,
        ts_name,
        initial_forecast_time,
        horizon;
        interval = get_interval(get_settings(model)),
    )
    _update_fuel_cost_values!(raw_values, parameter_array, name)
    return
end

# Function barrier: `raw_values` comes back from the reader abstractly typed, so the per-step
# loop is specialized here on its concrete runtime element type.
function _update_fuel_cost_values!(raw_values, parameter_array, name)
    for (t, value) in enumerate(raw_values)
        _set_param_value!(parameter_array, value, name, t)
    end
    return
end

# Mirror of the objective lines of the build step `add_pwl_cost_step!`: the PWL cost sense
# gives the block variables, their keys and the sign, and the IOM hook writes the term.
function update_variable_cost!(
    ::P,
    sense::IOM.AbstractPiecewiseLinearCostSense,
    container::OptimizationContainer,
    blocks::SparseAxisArray{JuMP.VariableRef},
    function_data::PSY.PiecewiseStepData,
    component::T,
    time_period::Int,
    power_units::IS.AbstractUnitSystem,
) where {P <: AbstractPiecewiseLinearSlopeParameter, T <: PSY.Component}
    component_name = PSY.get_name(component)
    converted_data =
        _converted_piecewise_data(container, function_data, component, power_units)
    slopes = PSY.get_y_coords(converted_data)
    pwl_vars =
        _pwl_block_variables(blocks, sense, component_name, time_period, length(slopes))
    dt = Dates.value(get_resolution(container)) / MILLISECONDS_IN_HOUR
    cost_expr =
        get_pwl_cost_expression_delta(pwl_vars, slopes, get_objective_sign(sense) * dt)
    add_pwl_term_to_objective!(
        sense,
        container,
        T,
        component_name,
        time_period,
        cost_expr,
        true,
    )
    return
end

function _pwl_block_variables(
    blocks::SparseAxisArray{JuMP.VariableRef},
    sense::IOM.AbstractPiecewiseLinearCostSense,
    component_name::String,
    time_period::Int,
    n_blocks::Int,
)
    pwl_vars = Vector{JuMP.VariableRef}(undef, n_blocks)
    for k in 1:n_blocks
        pwl_vars[k] = blocks[get_pwl_block_key(sense, component_name, k, time_period)]
    end
    return pwl_vars
end

"""
Re-add the time-variant scalar cost terms after the reset that precedes an in-place update.
Calls the build's own writers, which read the parameter values just written, so the update
keeps the build's `dt` scaling, must-run skips and no-load terms.
"""
function rewrite_variant_costs!(model::IOM.AbstractOptimizationModel)
    container = get_optimization_container(model)
    system = get_system(model)
    for device_model in values(IOM.get_device_models(get_template(model)))
        _rewrite_variant_costs!(container, device_model, system)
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
        devices = _built_components(container, StartupCostParameter, T, system)
        for U in _cost_variable_types(container, StartupCostParameter, T)
            IOM.add_start_up_cost!(container, U, devices, D)
        end
    end
    if has_container_key(container, ShutdownCostParameter, T)
        devices = _built_components(container, ShutdownCostParameter, T, system)
        for U in _cost_variable_types(container, ShutdownCostParameter, T)
            IOM.add_shut_down_cost!(container, U, devices, D)
        end
    end
    # Cost at min and a fuel price both price the OnVariable term; write it once per device.
    on_devices = T[]
    for P in
        (IncrementalCostAtMinParameter, DecrementalCostAtMinParameter, FuelCostParameter)
        has_container_key(container, P, T) || continue
        append!(on_devices, _built_components(container, P, T, system))
    end
    unique!(on_devices)
    filter!(d -> IOM.is_time_variant_proportional(PSY.get_operation_cost(d)), on_devices)
    if !isempty(on_devices) && has_container_key(container, OnVariable, T)
        POM.add_proportional_cost!(container, OnVariable, on_devices, D)
    end
    if has_container_key(container, FuelCostParameter, T)
        for d in _built_components(container, FuelCostParameter, T, system)
            op_cost = PSY.get_operation_cost(d)
            _has_time_variant_fuel_cost(op_cost) || continue
            energy_input_curve = PSY.get_variable_operation_cost(op_cost)
            IOM._add_time_varying_fuel_variable_cost!(
                container, ActivePowerVariable, d,
                PSY.get_energy_input_cost_time_series(energy_input_curve))
        end
    end
    return
end

# Components with a row in the parameter `P` of `T`.
_built_components(
    container::OptimizationContainer,
    ::Type{P},
    ::Type{T},
    system::PSY.System,
) where {P, T} =
    T[
        PSY.get_component(T, system, name) for
        name in axes(get_parameter_array(container, P, T), 1)
    ]

_cost_variable_types(container::OptimizationContainer, ::Type{P}, ::Type{T}) where {P, T} =
    IOM.get_variable_types(get_parameter_attributes(container, ParameterKey(P, T)))
