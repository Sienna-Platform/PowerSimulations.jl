function update_model!(
    model::IOM.AbstractOptimizationModel,
    source::SimulationState,
    ini_cond_chronology,
)
    TimerOutputs.@timeit RUN_SIMULATION_TIMER "Parameter Updates" begin
        update_parameters!(model, source)
    end
    TimerOutputs.@timeit RUN_SIMULATION_TIMER "Ini Cond Updates" begin
        update_initial_conditions!(model, source, ini_cond_chronology)
    end
    return
end

function update_parameters!(
    model::IOM.AbstractOptimizationModel,
    simulation_state::SimulationState,
)
    container = get_optimization_container(model)
    cost_function_unsynch(container)
    IOM.update_model_parameters!(container, model, simulation_state)
    # Parameters a time series reader serves refresh together, one read per reader.
    refreshed = _refresh_reader_parameters!(model)
    for key in keys(get_parameters(model))
        if key in refreshed
            _record_parameter_update(model, key)
        else
            update_parameter_values!(model, key, simulation_state)
        end
    end
    if _edits_in_place(container)
        rewrite_variant_costs!(model)
        objective = get_objective_expression(container)
        if IOM.has_variant_terms(objective) || !is_synchronized(container)
            update_objective_function!(container)
            set_synchronized_status!(objective, true)
        end
    end
    return
end
