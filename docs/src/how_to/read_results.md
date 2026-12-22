# [Read results](@id read_results)

Once a `DecisionModel` is solved via `solve!(model)` or a Simulation is executed via `execute!(sim)`, you can read the results in the REPL to explore and plot them.

## Read results of a Decision Problem

Once a `DecisionModel` is solved, results are accessed using `OptimizationProblemOutputs(model)` as follows:

```julia
# The DecisionModel is already constructed
build!(model; output_dir = mktempdir())
solve!(model)

results = OptimizationProblemOutputs(model)
```

The output will showcase the available expressions, parameters and variables to read. For example it will look like:

```raw
Start: 2020-01-01T00:00:00
End: 2020-01-03T23:00:00
Resolution: 60 minutes

PowerSimulations Problem Auxiliary variables Results
┌────────────────────────────────┐
│ TimeDurationOn__ThermalStandard │
│ TimeDurationOff__ThermalStandard│
└────────────────────────────────┘

PowerSimulations Problem Expressions Results
┌─────────────────────────────────────────────┐
│ ProductionCostExpression__RenewableDispatch │
│ ProductionCostExpression__ThermalStandard   │
└─────────────────────────────────────────────┘

PowerSimulations Problem Duals Results
┌──────────────────────────────────────┐
│ CopperPlateBalanceConstraint__System │
└──────────────────────────────────────┘

PowerSimulations Problem Parameters Results
┌────────────────────────────────────────────────────────────────────┐
│ ActivePowerTimeSeriesParameter__RenewableNonDispatch                │
│ RequirementTimeSeriesParameter__OnlineReserve__ReserveUp__Spin_Up_R3│
│ RequirementTimeSeriesParameter__OnlineReserve__ReserveUp__Reg_Up    │
│ ActivePowerTimeSeriesParameter__PowerLoad                           │
│ ActivePowerTimeSeriesParameter__RenewableDispatch                   │
│ RequirementTimeSeriesParameter__OnlineReserve__ReserveDown__Reg_Down│
│ RequirementTimeSeriesParameter__OnlineReserve__ReserveUp__Spin_Up_R1│
│ RequirementTimeSeriesParameter__OnlineReserve__ReserveUp__Spin_Up_R2│
└────────────────────────────────────────────────────────────────────┘

PowerSimulations Problem Variables Results
┌───────────────────────────────────────────────────────────────────┐
│ ActivePowerReserveVariable__OnlineReserve__ReserveUp__Spin_Up_R1   │
│ SystemBalanceSlackUp__System                                      │
│ ActivePowerReserveVariable__OnlineReserve__ReserveUp__Reg_Up       │
│ StopVariable__ThermalStandard                                      │
│ ActivePowerVariable__RenewableDispatch                             │
│ ActivePowerReserveVariable__OnlineReserve__ReserveDown__Reg_Down   │
│ SystemBalanceSlackDown__System                                     │
│ ActivePowerReserveVariable__OnlineReserve__ReserveUp__Spin_Up_R2   │
│ ActivePowerVariable__ThermalStandard                               │
│ StartVariable__ThermalStandard                                     │
│ ActivePowerReserveVariable__OnlineReserve__ReserveUp__Spin_Up_R3   │
│ OnVariable__ThermalStandard                                        │
└───────────────────────────────────────────────────────────────────┘
```

Then the following code can be used to read results:

```julia
# Read active power of Thermal Standard
thermal_active_power = read_variable(results, "ActivePowerVariable__ThermalStandard")

# Read max active power parameter of RenewableDispatch
renewable_param =
    read_parameter(results, "ActivePowerTimeSeriesParameter__RenewableDispatch")

# Read cost expressions of ThermalStandard units
cost_thermal = read_expression(results, "ProductionCostExpression__ThermalStandard")

# Read dual variables
dual_balance_constraint = read_dual(results, "CopperPlateBalanceConstraint__System")

# Read auxiliary variables
aux_var_result = read_aux_variable(results, "TimeDurationOn__ThermalStandard")
```

Results will be in the form of DataFrames that can be easily explored.

## Read results of a Simulation

A simulation writes its outputs to a folder, which `get_outputs_folder` returns.
Read that folder with [PowerAnalytics.jl](https://github.com/Sienna-Platform/PowerAnalytics.jl).

```julia
using PowerSimulations
using PowerSystems
import PowerAnalytics as PA

# The Simulation is already constructed
build!(sim)
execute!(sim; enable_progress_bar = true)

outputs = PA.load_simulation_outputs(get_outputs_folder(sim))
```

`PA.list_model_names(outputs)` lists the models of the run in execution order, including the `EmulationModel` if there is one.
Read one model at a time:

```julia
uc_outputs = PA.get_model_outputs(outputs, "UC")
```

To see what a model wrote, list its dataset names by kind: `PA.VariableName`, `PA.ParameterName`, `PA.DualName`, `PA.AuxVariableName`, or `PA.ExpressionName`.

```julia
PA.list_dataset_names(uc_outputs, PA.VariableName)
```

### Reading the "realized" solution (i.e. the interval)

`PA.read_realized` joins the interval of every solve into one `DataFrame` that covers the whole simulation:

```julia
power_key = PA.VariableName(ActivePowerVariable, ThermalStandard)
thermal_active_power = PA.read_realized(uc_outputs, power_key)
```

The result has the columns `DateTime`, `name`, and `value`.
For one column per component, pass `table_format = IS.TableFormat.WIDE`, after `import InfrastructureSystems as IS`.

### Reading the solution of each solve

`PA.read_executions` returns a sorted dictionary with one `DataFrame` per solve, keyed by the initial time of the solve.
Each `DataFrame` covers the full horizon, including the look-ahead beyond the interval.

```julia
thermal_executions = PA.read_executions(uc_outputs, power_key)
```

The `start_time` and `len` keywords select a range of solves.

### Reading optimizer statistics

```julia
optimizer_stats = PA.read_output_table(uc_outputs, "optimizer_stats")
```
