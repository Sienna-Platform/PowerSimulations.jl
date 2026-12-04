function IOM.update_initial_conditions!(
    model::IOM.AbstractOptimizationModel,
    state::SimulationState,
    ::InterProblemChronology,
)
    for key in keys(get_initial_conditions(model))
        IOM.update_initial_conditions!(model, key, state)
    end
    return
end

function IOM.update_initial_conditions!(
    ::IOM.AbstractOptimizationModel,
    ::SimulationState,
    ::IntraProblemChronology,
)
    error("Not Implemented yet")
    return
end

function IOM.update_initial_conditions!(
    ics::T,
    state::SimulationState,
    model_resolution::Dates.Millisecond,
) where {
    T <: Union{
        Vector{
            Union{
                InitialCondition{InitialTimeDurationOn, Nothing},
                InitialCondition{InitialTimeDurationOn, Float64},
            },
        },
        Vector{
            Union{
                InitialCondition{InitialTimeDurationOn, Nothing},
                InitialCondition{InitialTimeDurationOn, JuMP.VariableRef},
            },
        },
    },
}
    isempty(ics) && return
    component_type = get_component_type(first(ics))
    key = AuxVarKey(TimeDurationOn, component_type)
    var_val = get_system_state_value(state, key)
    state_resolution = get_data_resolution(get_system_state_data(state, key))
    # The state data is stored in the state resolution (i.e. lowest resolution among all models)
    # so this step scales the data to the model resolution.
    scale = model_resolution / state_resolution
    for ic in ics
        isnothing(get_value(ic)) && continue
        set_ic_quantity!(ic, _get_state_value(var_val, key, get_component_name(ic)) / scale)
    end
    return
end

function IOM.update_initial_conditions!(
    ics::T,
    state::SimulationState,
    model_resolution::Dates.Millisecond,
) where {
    T <: Union{
        Vector{
            Union{
                InitialCondition{InitialTimeDurationOff, Nothing},
                InitialCondition{InitialTimeDurationOff, Float64},
            },
        },
        Vector{
            Union{
                InitialCondition{InitialTimeDurationOff, Nothing},
                InitialCondition{InitialTimeDurationOff, JuMP.VariableRef},
            },
        },
    },
}
    isempty(ics) && return
    component_type = get_component_type(first(ics))
    key = AuxVarKey(TimeDurationOff, component_type)
    var_val = get_system_state_value(state, key)
    state_resolution = get_data_resolution(get_system_state_data(state, key))
    # The state data is stored in the state resolution (i.e. lowest resolution among all models)
    # so this step scales the data to the model resolution.
    scale = model_resolution / state_resolution
    for ic in ics
        isnothing(get_value(ic)) && continue
        set_ic_quantity!(ic, _get_state_value(var_val, key, get_component_name(ic)) / scale)
    end
    return
end

# A unit that no model commits is on when it is must-run. A hydro unit is on unless a model
# commits it.
_is_on_without_status(comp::PSY.Component) = POM.is_must_run(comp)
_is_on_without_status(::PSY.HydroGen) = true

function _set_initial_power_with_status!(
    ic::InitialCondition,
    status_val::Float64,
    var_val::Float64,
    comp::PSY.Component,
    comp_name::String,
)
    if !isapprox(status_val, 0.0; atol = ABSOLUTE_TOLERANCE)
        (; min, max) = PSY.get_active_power_limits(comp, u"SU")
        if var_val <= max && var_val >= min
            set_ic_quantity!(ic, var_val)
        elseif isapprox(min - var_val, 0.0; atol = ABSOLUTE_TOLERANCE)
            set_ic_quantity!(ic, min)
        elseif isapprox(var_val - max, 0.0; atol = ABSOLUTE_TOLERANCE)
            set_ic_quantity!(ic, max)
        else
            error("Variable value $(var_val) for ActivePowerVariable \\
                  Status value $(status_val) for OnVariable \\
                  $(typeof(comp))-$(comp_name) is out of bounds [$(min), $(max)].")
        end
    else
        if !isapprox(var_val, 0.0; atol = ABSOLUTE_TOLERANCE)
            error("Status and Power variables don't match for $comp_name. \\
            ActivePowerVariable: $(var_val)\\
            Status value: $(status_val) for OnVariable")
        end
        set_ic_quantity!(ic, 0.0)
    end
    return
end

function _update_initial_power!(
    ic::InitialCondition,
    state::SimulationState,
    status_key::VariableKey,
    var_val::Float64,
    comp::PSY.Component,
    comp_name::String,
)
    status_val = 1.0
    if !POM.is_must_run(comp)
        status_val = _get_state_value(
            get_system_state_value(state, status_key),
            status_key,
            comp_name,
        )
    end
    _set_initial_power_with_status!(ic, status_val, var_val, comp, comp_name)
    return
end

# Without a commitment, the power of a hydro unit is inside its model bounds, which can be
# below the PSY minimum power (a pump with a reservation generates 0).
function _update_initial_power!(
    ic::InitialCondition,
    state::SimulationState,
    status_key::VariableKey,
    var_val::Float64,
    comp::PSY.HydroGen,
    comp_name::String,
)
    system_states = get_system_states(state)
    if POM.is_must_run(comp) || !has_dataset(system_states, status_key) ||
       !_has_component(get_dataset(system_states, status_key), comp_name)
        set_ic_quantity!(ic, var_val)
        return
    end
    status_val = _get_state_value(
        get_system_state_value(state, status_key),
        status_key,
        comp_name,
    )
    _set_initial_power_with_status!(ic, status_val, var_val, comp, comp_name)
    return
end

function IOM.update_initial_conditions!(
    ics::T,
    state::SimulationState,
    ::Dates.Millisecond,
) where {
    T <: Union{
        Vector{
            Union{
                InitialCondition{DevicePower, Nothing},
                InitialCondition{DevicePower, Float64},
            },
        },
        Vector{
            Union{
                InitialCondition{DevicePower, Nothing},
                InitialCondition{DevicePower, JuMP.VariableRef},
            },
        },
    },
}
    isempty(ics) && return
    comp_type = get_component_type(first(ics))
    power_key = VariableKey(ActivePowerVariable, comp_type)
    status_key = VariableKey(OnVariable, comp_type)
    power_vals = get_system_state_value(state, power_key)
    for ic in ics
        comp_name = get_component_name(ic)
        comp = IOM.get_component(ic)
        var_val = _get_state_value(power_vals, power_key, comp_name)
        _update_initial_power!(ic, state, status_key, var_val, comp, comp_name)
    end
    return
end

_status_variable(::Type{DeviceStatus}) = OnVariable
_status_variable(::Type{DeviceReservationStatus}) = ReservationVariable

function IOM.update_initial_conditions!(
    ics::T,
    state::SimulationState,
    ::Dates.Millisecond,
) where {
    S <: Union{DeviceStatus, DeviceReservationStatus},
    T <: Union{
        Vector{Union{InitialCondition{S, Nothing}, InitialCondition{S, Float64}}},
        Vector{Union{InitialCondition{S, Nothing}, InitialCondition{S, JuMP.VariableRef}}},
    },
}
    isempty(ics) && return
    key = VariableKey(_status_variable(S), get_component_type(first(ics)))
    var_val = get_system_state_value(state, key)
    for ic in ics
        isnothing(get_value(ic)) && continue
        set_ic_quantity!(ic, _get_state_value(var_val, key, get_component_name(ic)))
    end
    return
end

function IOM.update_initial_conditions!(
    ics::T,
    state::SimulationState,
    ::Dates.Millisecond,
) where {
    T <: Union{
        Vector{
            Union{
                InitialCondition{DeviceAboveMinPower, Nothing},
                InitialCondition{DeviceAboveMinPower, Float64},
            },
        },
        Vector{
            Union{
                InitialCondition{DeviceAboveMinPower, Nothing},
                InitialCondition{DeviceAboveMinPower, JuMP.VariableRef},
            },
        },
    },
}
    isempty(ics) && return
    key = VariableKey(PowerAboveMinimumVariable, get_component_type(first(ics)))
    var_val = get_system_state_value(state, key)
    for ic in ics
        set_ic_quantity!(ic, _get_state_value(var_val, key, get_component_name(ic)))
    end
    return
end

function IOM.update_initial_conditions!(
    ics::T,
    state::SimulationState,
    ::Dates.Millisecond,
) where {
    T <: Union{
        Vector{
            Union{
                InitialCondition{InitialEnergyLevel, Nothing},
                InitialCondition{InitialEnergyLevel, Float64},
            },
        },
        Vector{
            Union{
                InitialCondition{InitialEnergyLevel, Nothing},
                InitialCondition{InitialEnergyLevel, JuMP.VariableRef},
            },
        },
    },
}
    isempty(ics) && return
    key = VariableKey(EnergyVariable, get_component_type(first(ics)))
    var_val = get_system_state_value(state, key)
    for ic in ics
        set_ic_quantity!(ic, _get_state_value(var_val, key, get_component_name(ic)))
    end
    return
end

function IOM.update_initial_conditions!(
    ics::T,
    state::SimulationState,
    ::Dates.Millisecond,
) where {
    T <: Union{
        Vector{
            Union{
                InitialCondition{InitialReservoirVolume, Nothing},
                InitialCondition{InitialReservoirVolume, Float64},
            },
        },
        Vector{
            Union{
                InitialCondition{InitialReservoirVolume, Nothing},
                InitialCondition{InitialReservoirVolume, JuMP.VariableRef},
            },
        },
    },
}
    isempty(ics) && return
    key = VariableKey(HydroReservoirVolumeVariable, get_component_type(first(ics)))
    var_val = get_system_state_value(state, key)
    for ic in ics
        set_ic_quantity!(ic, _get_state_value(var_val, key, get_component_name(ic)))
    end
    return
end
