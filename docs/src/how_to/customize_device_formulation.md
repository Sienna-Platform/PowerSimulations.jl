# [How to customize a device formulation](@id customize_device_formulation)

```@meta
CurrentModule = PowerSimulations
```

Extend an existing device formulation when you want to add a custom time-series parameter and constraint while keeping the built-in variables, bounds, costs, and dual handling intact.

Before writing custom construction methods, verify that you need a formulation extension rather than a lighter customization:

| Goal                                                 | Recommended level                                                              |
|:---------------------------------------------------- |:------------------------------------------------------------------------------ |
| Change technical limits, costs, or forecasts         | Edit data on the [`PowerSystems.System`](@extref)                              |
| Switch between existing mathematical models          | Select a different formulation in the [`ProblemTemplate`](@ref)                |
| Add a device-specific parameter or constraint        | Extend [`construct_device!`](@ref) and [`add_constraints!`](@ref) (this guide) |
| Introduce a new variable in a custom operation model | Follow [Register a variable in a custom operation model](@ref)                 |

Each step below starts with the general instructions and follows immediately with a running worked example that adds a binary availability schedule to [`ThermalStandardUnitCommitment`](@ref) for [`PowerSystems.ThermalStandard`](@extref) generators on active-power networks.

!!! tip "Finding built-in definitions in the codebase"
    
    Use Julia's REPL introspection to locate the exact built-in method you are extending before writing a new dispatch:
    
      - `@which PSI.construct_device!(container, sys, PSI.ArgumentConstructStage(), model, network_model)` — jump to the built-in device constructor.
      - `methods(PSI.get_default_time_series_names)` — list existing default parameter-to-time-series mappings.
      - `subtypes(PSI.TimeSeriesParameter)` — inspect built-in time-series parameter types.
    
    Key source directories in `PowerSimulations.jl`:
    
      - `src/devices_models/device_constructors/` — two-stage [`construct_device!`](@ref) methods.
      - `src/devices_models/devices/` — device traits, [`get_default_time_series_names`](@ref), [`get_multiplier_value`](@ref), and [`add_constraints!`](@ref).
      - `src/core/parameters.jl` — built-in parameter types and [`get_parameter_column_refs`](@ref).

```@setup custom_formulation
using Dates
using JuMP
using HiGHS
using PowerSystems
using PowerSimulations
using PowerSystemCaseBuilder
import PowerSystems as PSY
import PowerSimulations as PSI

sys = build_system(PSITestSystems, "c_sys5_uc")
initial_times = PSY.get_forecast_initial_times(sys)
horizon_hours = 24
outage_unit = "Park City"
outage_hours = 9:16

for gen in PSY.get_components(PSY.ThermalStandard, sys)
    data = Dict{DateTime, Vector{Float64}}()
    for t0 in initial_times
        schedule = ones(Float64, horizon_hours)
        if PSY.get_name(gen) == outage_unit
            schedule[outage_hours] .= 0.0
        end
        data[t0] = schedule
    end
    PSY.add_time_series!(
        sys,
        gen,
        PSY.Deterministic("availability", data, Hour(1)),
    )
end
```

## 1. State the equation and supported combinations

Write the mathematical constraint before defining dispatch methods. Identify:

  - **Variables and parameters:** reuse an existing variable type (such as [`OnVariable`](@ref)) whenever it already has the right meaning.
  - **Units and scaling:** determine whether each term is dimensionless, per-unit on system base, or requires an interval-duration factor (for energy constraints).
  - **Dispatch scope:** specify which `(component, device formulation, network formulation)` combinations the extension supports, and ensure unsupported combinations fail explicitly.

### Example: thermal availability constraint

For [`PowerSystems.ThermalStandard`](@extref) under [`ThermalStandardUnitCommitment`](@ref) on active-power networks (`PSI.PM.AbstractActivePowerModel`), enforce:

```math
u_{g,t} \leq a_{g,t}, \qquad a_{g,t} \in \{0, 1\},
```

where ``u_{g,t}`` is the existing [`OnVariable`](@ref) and ``a_{g,t}`` is a custom time-series parameter. When ``a_{g,t} = 0``, the unit cannot be committed (and built-in generation limits force active power to zero); when ``a_{g,t} = 1``, commitment is permitted. Both terms are dimensionless, so no base-power or duration scaling is needed.

## 2. Define label types and parameter traits

Define lightweight marker structs subtyping `TimeSeriesParameter` (for external time-varying schedules; subtype `RightHandSideParameter` when a non-time-series RHS parameter is needed) and `ConstraintType` (to key and retrieve your constraint container). Then specialize the trait methods for your parameter:

  - `convert_result_to_natural_units(::Type{MyParam})`: return `false` for dimensionless quantities and `true` when per-unit values should convert to natural units on read.
  - `should_write_resulting_value(::Type{MyParam})`: return `true` to store parameter values in results for auditing with [`read_parameter`](@ref).
  - [`get_multiplier_value`](@ref): return the component- and formulation-specific scaling factor applied to raw parameter values.
  - [`_unwrap_for_param`](@ref) *(optional)*: validate or normalize time-series elements on initial load and recurrent forecast updates.

Answer these design questions before implementing the traits:

| Decision              | Questions to answer                                                                              |
|:--------------------- |:------------------------------------------------------------------------------------------------ |
| Meaning and domain    | Is it a binary status, fraction, power limit, price, or energy quantity? Which values are valid? |
| Input and model units | Is input normalized, MW, MWh, or per unit? Where is any conversion performed?                    |
| Scaling               | Does the constraint need a capacity, sign, duration, or other multiplier?                        |
| Data shape            | Is there one scalar per device and time step, or are additional axes needed?                     |
| Mapping and coverage  | Which time-series name and type are required, and what happens if a device lacks it?             |
| Update lifetime       | Is the value constant at build time or updated across forecast windows?                          |
| Results               | Should values be saved to results, and should reading convert their units?                       |
| Dispatch scope        | Which `(component, formulation, network)` combinations are supported, and which must error?      |

### Example: availability parameter, constraint, and validation

`PowerSimulations` re-exports `PowerModels` internally as `PSI.PM`, so you do not need a separate `PowerModels` dependency to dispatch on network model supertypes.

```@example custom_formulation
import JuMP
import PowerSystems as PSY
import PowerSimulations as PSI

struct ThermalAvailabilityParameter <: PSI.TimeSeriesParameter end
struct ThermalAvailabilityConstraint <: PSI.ConstraintType end

PSI.convert_result_to_natural_units(::Type{ThermalAvailabilityParameter}) = false
PSI.should_write_resulting_value(::Type{ThermalAvailabilityParameter}) = true
PSI.get_multiplier_value(
    ::ThermalAvailabilityParameter,
    ::PSY.ThermalStandard,
    ::PSI.ThermalStandardUnitCommitment,
) = 1.0

function PSI._unwrap_for_param(::ThermalAvailabilityParameter, value, expected_axes)
    if !(value isa Real) || !(value == 0 || value == 1)
        throw(ArgumentError("Thermal availability must be 0 (offline) or 1 (available)"))
    end
    return Float64(value)
end
nothing # hide
```

## 3. Expose an opt-in configuration helper

Write a helper function that starts from [`get_default_time_series_names`](@ref), merges your new `ParameterType => time_series_name` entry into a `Dict{Type{<:PSI.ParameterType}, String}`, and forwards `kwargs...` to [`DeviceModel`](@ref). Avoid globally replacing [`get_default_time_series_names`](@ref) so unmodified device models retain default behavior.

Gate all custom construction logic on `haskey(get_time_series_names(model), MyParam)` using [`get_time_series_names`](@ref).

### Example: `availability_device_model`

```@example custom_formulation
function availability_device_model(;
    time_series_names = PSI.get_default_time_series_names(
        PSY.ThermalStandard,
        PSI.ThermalStandardUnitCommitment,
    ),
    kwargs...,
)
    names = Dict{Type{<:PSI.ParameterType}, String}(time_series_names)
    names[ThermalAvailabilityParameter] = "availability"
    return PSI.DeviceModel(
        PSY.ThermalStandard,
        PSI.ThermalStandardUnitCommitment;
        time_series_names = names,
        kwargs...,
    )
end
nothing # hide
```

## 4. Extend `construct_device!` for `ArgumentConstructStage`

`PowerSimulations` builds an [`OptimizationContainer`](@ref) in two stages:

| Stage                    | Responsibility                                               |
|:------------------------ |:------------------------------------------------------------ |
| `ArgumentConstructStage` | Register variables, parameters, and expression contributions |
| `ModelConstructStage`    | Add constraints, objective terms, and dual containers        |

In your `ArgumentConstructStage` method for [`construct_device!`](@ref):

 1. Delegate to the built-in argument stage via [`Core.invoke`](@extref) with the parent abstract formulation type (for example, [`AbstractStandardUnitCommitment`](@ref)) so standard variables and parameters are created first.
 2. Check whether `MyParam` is present in [`get_time_series_names`](@ref).
 3. Select devices with [`get_available_components`](@ref get_available_components(::DeviceModel, ::PSY.System)) so availability, subsystem selection, and `filter_function` are respected.
 4. Verify that every selected device has the required time series using [`get_default_time_series_type`](@ref) and [`InfrastructureSystems.has_time_series`](@extref InfrastructureSystems :jl:method:`InfrastructureSystems.has_time_series-Tuple{Union{InfrastructureSystems.InfrastructureSystemsComponent, InfrastructureSystems.SupplementalAttribute}}`), throwing [`Core.ArgumentError`](@extref) (identifying the component with [`InfrastructureSystems.get_name`](@extref InfrastructureSystems :jl:method:`InfrastructureSystems.get_name-Tuple{InfrastructureSystems.InfrastructureSystemsComponent}`)) if any device is missing it.
 5. Register the parameter container with [`add_parameters!`](@ref).

### Example: registering `ThermalAvailabilityParameter`

```@example custom_formulation
function PSI.construct_device!(
    container::PSI.OptimizationContainer,
    sys::PSY.System,
    stage::PSI.ArgumentConstructStage,
    model::PSI.DeviceModel{PSY.ThermalStandard, PSI.ThermalStandardUnitCommitment},
    network_model::PSI.NetworkModel{<:PSI.PM.AbstractActivePowerModel},
)
    invoke(
        PSI.construct_device!,
        Tuple{
            PSI.OptimizationContainer,
            PSY.System,
            PSI.ArgumentConstructStage,
            PSI.DeviceModel{PSY.ThermalStandard, <:PSI.AbstractStandardUnitCommitment},
            PSI.NetworkModel{<:PSI.PM.AbstractActivePowerModel},
        },
        container,
        sys,
        stage,
        model,
        network_model,
    )
    names = PSI.get_time_series_names(model)
    if haskey(names, ThermalAvailabilityParameter)
        devices = PSI.get_available_components(model, sys)
        ts_type = PSI.get_default_time_series_type(container)
        for device in devices
            PSY.has_time_series(device, ts_type, names[ThermalAvailabilityParameter]) ||
                throw(
                    ArgumentError(
                        "Missing availability time series for $(PSY.get_name(device))",
                    ),
                )
        end
        PSI.add_parameters!(container, ThermalAvailabilityParameter, devices, model)
    end
    return
end
nothing # hide
```

## 5. Implement `add_constraints!`

In your custom [`add_constraints!`](@ref) method:

 1. Allocate the constraint container with [`add_constraints_container!`](@ref) keyed by `(MyConstraint(), MyComponent)` over device names and [`get_time_steps`](@ref).
 2. Retrieve the existing variable container with [`get_variable`](@ref), the custom parameter container with [`get_parameter`](@ref), and the JuMP model with [`get_jump_model`](@ref).
 3. Loop over devices, fetch each device's parameter references with [`get_parameter_column_refs`](@ref) (do not index the parameter array directly by component name; see [`get_parameter_column_refs`](@ref) for UUID-backed shared row behavior), and store anonymous [`JuMP.@constraint`](@extref) references in the container.

### Example: adding `ThermalAvailabilityConstraint`

```@example custom_formulation
function PSI.add_constraints!(
    container::PSI.OptimizationContainer,
    ::Type{ThermalAvailabilityConstraint},
    ::Type{PSI.OnVariable},
    ::Type{ThermalAvailabilityParameter},
    devices::PSI.IS.FlattenIteratorWrapper{PSY.ThermalStandard},
    ::PSI.DeviceModel{PSY.ThermalStandard, PSI.ThermalStandardUnitCommitment},
    ::PSI.NetworkModel{<:PSI.PM.AbstractActivePowerModel},
)
    time_steps = PSI.get_time_steps(container)
    names = PSY.get_name.(devices)
    constraints = PSI.add_constraints_container!(
        container,
        ThermalAvailabilityConstraint(),
        PSY.ThermalStandard,
        names,
        time_steps,
    )
    on = PSI.get_variable(container, PSI.OnVariable(), PSY.ThermalStandard)
    availability = PSI.get_parameter(
        container,
        ThermalAvailabilityParameter(),
        PSY.ThermalStandard,
    )
    jump_model = PSI.get_jump_model(container)
    for name in names
        refs = PSI.get_parameter_column_refs(availability, name)
        for t in time_steps
            constraints[name, t] = JuMP.@constraint(jump_model, on[name, t] <= refs[t])
        end
    end
    return
end
nothing # hide
```

## 6. Extend `construct_device!` for `ModelConstructStage` and guard unsupported networks

In your `ModelConstructStage` methods for [`construct_device!`](@ref):

 1. If `MyParam` is configured on `model`, select devices with [`get_available_components`](@ref get_available_components(::DeviceModel, ::PSY.System)) and call your [`add_constraints!`](@ref) method **before** delegating to the built-in stage so requested dual containers can include your constraint.
 2. Delegate to the built-in model stage via [`Core.invoke`](@extref) (or implement the full built-in stage body explicitly—never both, which duplicates variables or constraints).
 3. Add a guard method for unsupported [`NetworkModel`](@ref) formulations (for example, [`PowerModels.AbstractPowerModel`](@extref) when only `PSI.PM.AbstractActivePowerModel` is supported) that throws [`Core.ArgumentError`](@extref) if `MyParam` is enabled, and otherwise delegates via [`Core.invoke`](@extref).

### Example: wiring the model stage and network guard

```@example custom_formulation
function PSI.construct_device!(
    container::PSI.OptimizationContainer,
    sys::PSY.System,
    stage::PSI.ModelConstructStage,
    model::PSI.DeviceModel{PSY.ThermalStandard, PSI.ThermalStandardUnitCommitment},
    network_model::PSI.NetworkModel{<:PSI.PM.AbstractActivePowerModel},
)
    if haskey(PSI.get_time_series_names(model), ThermalAvailabilityParameter)
        devices = PSI.get_available_components(model, sys)
        PSI.add_constraints!(
            container,
            ThermalAvailabilityConstraint,
            PSI.OnVariable,
            ThermalAvailabilityParameter,
            devices,
            model,
            network_model,
        )
    end
    invoke(
        PSI.construct_device!,
        Tuple{
            PSI.OptimizationContainer,
            PSY.System,
            PSI.ModelConstructStage,
            PSI.DeviceModel{PSY.ThermalStandard, <:PSI.AbstractStandardUnitCommitment},
            PSI.NetworkModel{<:PSI.PM.AbstractActivePowerModel},
        },
        container,
        sys,
        stage,
        model,
        network_model,
    )
    return
end

function PSI.construct_device!(
    container::PSI.OptimizationContainer,
    sys::PSY.System,
    stage::PSI.ModelConstructStage,
    model::PSI.DeviceModel{PSY.ThermalStandard, PSI.ThermalStandardUnitCommitment},
    network_model::PSI.NetworkModel{<:PSI.PM.AbstractPowerModel},
)
    haskey(PSI.get_time_series_names(model), ThermalAvailabilityParameter) &&
        throw(ArgumentError("The availability example requires an active-power network"))
    invoke(
        PSI.construct_device!,
        Tuple{
            PSI.OptimizationContainer,
            PSY.System,
            PSI.ModelConstructStage,
            PSI.DeviceModel{PSY.ThermalStandard, <:PSI.AbstractStandardUnitCommitment},
            PSI.NetworkModel{<:PSI.PM.AbstractPowerModel},
        },
        container,
        sys,
        stage,
        model,
        network_model,
    )
    return
end
nothing # hide
```

## 7. Attach data, build, solve, and verify

Attach the required time series to every targeted component, configure your [`ProblemTemplate`](@ref) with [`set_device_model!`](@ref) using your opt-in helper, and run [`build!`](@ref) and [`solve!`](@ref) on a [`DecisionModel`](@ref). Read both the parameter and the constrained variable from [`OptimizationProblemResults`](@ref) using [`read_parameter`](@ref) and [`read_variable`](@ref), and assert that units, scaling, and constraint enforcement match your specification.

### Example: building, solving, and checking `"Park City"`

In this example, `sys` is a unit commitment test system with a 24-hour binary `"availability"` [`InfrastructureSystems.Deterministic`](@extref) forecast attached to every [`PowerSystems.ThermalStandard`](@extref) unit, where `"Park City"` is set offline (`0.0`) during hours 9–16.

Build and solve a [`DecisionModel`](@ref) with [`CopperPlatePowerModel`](@ref) and [`PowerSystems.PowerLoad`](@extref) modeled by [`StaticPowerLoad`](@ref), then verify that commitment is `0` whenever availability is `0`:

```@example custom_formulation
template = ProblemTemplate(CopperPlatePowerModel)
set_device_model!(template, availability_device_model())
set_device_model!(template, PSY.PowerLoad, StaticPowerLoad)

model = DecisionModel(
    template,
    sys;
    optimizer = optimizer_with_attributes(HiGHS.Optimizer, "output_flag" => false),
    horizon = Hour(24),
)
build!(model; output_dir = mktempdir())
solve!(model)

results = OptimizationProblemResults(model)
avail_df = read_parameter(results, "ThermalAvailabilityParameter__ThermalStandard")
on_df = read_variable(results, "OnVariable__ThermalStandard")

park_avail = filter(:name => ==("Park City"), avail_df)
park_on = filter(:name => ==("Park City"), on_df)

@assert all(park_on.value .<= park_avail.value .+ 1e-6)
@assert all(isapprox.(park_on.value[park_avail.value .== 0.0], 0.0; atol = 1e-6))

println("Park City availability (hours 7-18): ", Int.(round.(park_avail.value[7:18])))
println("Park City commitment   (hours 7-18): ", Int.(round.(park_on.value[7:18])))
for sig in ( # hide
    Tuple{
        PSI.OptimizationContainer,
        PSY.System,
        PSI.ArgumentConstructStage,
        PSI.DeviceModel{PSY.ThermalStandard, PSI.ThermalStandardUnitCommitment},
        PSI.NetworkModel{PSI.CopperPlatePowerModel},
    }, # hide
    Tuple{
        PSI.OptimizationContainer,
        PSY.System,
        PSI.ModelConstructStage,
        PSI.DeviceModel{PSY.ThermalStandard, PSI.ThermalStandardUnitCommitment},
        PSI.NetworkModel{PSI.CopperPlatePowerModel},
    }, # hide
    Tuple{
        PSI.OptimizationContainer,
        PSY.System,
        PSI.ModelConstructStage,
        PSI.DeviceModel{PSY.ThermalStandard, PSI.ThermalStandardUnitCommitment},
        PSI.NetworkModel{PSI.ACPPowerModel},
    }, # hide
) # hide
    m = which(PSI.construct_device!, sig) # hide
    if m.module === (@__MODULE__) # hide
        Base.delete_method(m) # hide
    end # hide
end # hide
```
