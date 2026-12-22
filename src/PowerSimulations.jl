isdefined(Base, :__precompile__) && __precompile__()
module PowerSimulations

#################################################################################
# Exports — simulation orchestration (PSI's own API)
export Simulation
export SimulationModels
export SimulationSequence
export SimulationPartitions
export SimulationPartitionResults
export InterProblemChronology
export IntraProblemChronology
export build!
export execute!
export solve!
export run!
export get_simulation_model
export get_outputs_folder
export run_parallel_simulation
export process_simulation_partition_cli_args
export join_simulation
export list_simulation_events
export show_simulation_events
export show_recorder_events
export get_num_partitions

#################################################################################
# Imports
import DataStructures: OrderedDict
import Logging
import JuMP
import JuMP.Containers: DenseAxisArray, SparseAxisArray
import JSON
import PowerSystems as PSY
import PowerSystems: @u_str, PerUnit
import InfrastructureSystems as IS
import InfrastructureSystems: @assert_op, get_name
import PowerNetworkMatrices as PNM
import PowerSystems:
    get_components, get_component, get_available_components, get_available_component,
    get_groups, get_available_groups

using InfrastructureOptimizationModels
using PowerOperationsModels
import InfrastructureOptimizationModels as IOM
import PowerOperationsModels as POM

# IOM and POM each define their own `const COST_EPSILON = 1e-3`; re-exporting both via the
# `names(m)` loop below leaves the name ambiguous (undefined) in PowerSimulations. Importing it
# explicitly from one side resolves the ambiguity with a real binding.
import InfrastructureOptimizationModels: COST_EPSILON

# Unexported IOM surface PSI orchestrates with. Extend this block; never qualify at call sites.
import InfrastructureOptimizationModels:
    get_status, set_status!, get_output_dir, set_output_dir!, get_run_status,
    is_synchronized, set_synchronized_status!, get_store_params, advance_execution_count!,
    get_executions, set_executions!, get_initial_time, is_built, warm_start_enabled,
    _pre_solve_model_checks, solve_model!, empty_time_series_cache!, register_recorders!,
    unregister_recorders!, configure_logging, get_current_timestamp, set_simulation_number!,
    get_sequence_uuid, set_sequence_uuid!, cost_function_unsynch,
    update_objective_function!, CONTAINER_KEY_EMPTY_META
import InfrastructureOptimizationModels: ModelStoreParams, get_system_uuid
import InfrastructureOptimizationModels:
    InMemoryDataset, DatasetContainer, make_system_state, get_dataset, set_dataset!,
    has_dataset, get_dataset_keys, get_dataset_values, set_dataset_values!,
    get_dataset_value, set_last_recorded_row!, get_update_timestamp, set_update_timestamp!,
    get_last_recorded_value, get_num_rows, get_data_resolution, get_end_of_step_timestamp,
    get_value_timestamp, set_value!, get_column_names
import InfrastructureOptimizationModels:
    get_parameter_attributes, get_parameter_array, get_parameter_multiplier_array,
    get_attribute_key, get_attribute_key_string, get_variable_types_string,
    get_time_series_name, _get_ts_uuid, _set_param_value_at!,
    ValidDataParamEltypes, TimeSeriesAttributes, VariableValueAttributes,
    CostFunctionAttributes, EventParametersAttributes, NoAttributes,
    get_time_series_window, get_time_series_reader!
import InfrastructureOptimizationModels:
    get_variables, get_parameters, get_time_steps, find_timestamp_index,
    get_column_names_from_axis_array, should_write_resulting_value,
    get_deterministic_time_series_type, get_time_series_values!
import InfrastructureOptimizationModels:
    ABSOLUTE_TOLERANCE, AbstractAffectFeedforward, encode_key_as_string, get_container_keys,
    get_parameters_values, get_piecewise_curve_per_system_unit, get_store_container_type,
    InitialConditionKey, is_time_variant, JuMPConstraintArray, JuMPFloatArray,
    JuMPVariableTensor, lookup_additional_axes, MILLISECONDS_IN_HOUR,
    ObjectiveFunctionParameter, TimeSeriesParameter, UNSET_HORIZON, UNSET_INI_TIME,
    UNSET_INTERVAL, UNSET_RESOLUTION, unwrap_for_param
import InfrastructureOptimizationModels: assign_maybe_broadcast!, fix_maybe_broadcast!
import InfrastructureOptimizationModels:
    get_current_time, get_problem_type, MISSING_INITIAL_CONDITIONS_TIME_COUNT,
    RUN_SIMULATION_TIMER
import PowerOperationsModels:
    get_parameter_field, DeviceAboveMinPower, get_feedforward_meta, requires_reconciliation,
    BUILD_PROBLEMS_TIMER
import InfrastructureOptimizationModels: get_pwl_anchor_points, get_pwl_offset_multipliers

import TimerOutputs
import ProgressMeter
import Distributed
import Random
import Random: AbstractRNG
import Dates
import DataFrames
import DataFrames: DataFrame, Not
import PrettyTables

# Re-export the IOM and POM public API so `using PowerSimulations` is sufficient (spec D1).
for m in (InfrastructureOptimizationModels, PowerOperationsModels)
    for n in names(m)
        n === nameof(m) && continue
        @eval export $n
    end
end

################################################################################
const PSI = PowerSimulations

function progress_meter_enabled()
    return isa(stderr, Base.TTY) &&
           (get(ENV, "CI", nothing) != "true") &&
           (get(ENV, "RUNNING_PSI_TESTS", nothing) != "true")
end

using DocStringExtensions

@template DEFAULT = """
                    $(TYPEDSIGNATURES)
                    $(DOCSTRING)
                    """

# Includes — order matters. Constants and types before their users.
include("core/definitions.jl")
include("initial_conditions/initial_condition_chronologies.jl")
include("initial_conditions/update_initial_conditions.jl")
include("simulation/simulation_models.jl")
include("simulation/simulation_state.jl")
include("simulation/initial_condition_update_simulation.jl")
include("simulation/get_components_interface.jl")
include("simulation/simulation_partitions.jl")
include("simulation/simulation_partition_results.jl")
include("simulation/simulation_sequence.jl")
include("simulation/simulation_internal.jl")
include("simulation/simulation.jl")
include("simulation/simulation_outputs.jl")
include("simulation/simulation_component_checks.jl")
include("simulation/simulation_events.jl")
include("operation/operation_model_simulation_interface.jl")
include("parameters/update_container_parameter_values.jl")
include("parameters/update_cost_parameters.jl")
include("parameters/update_parameters.jl")

include("utils/print_pt_v3.jl")
include("utils/time_series_consistency.jl")
include("utils/recorder_events.jl")

end
