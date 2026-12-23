import PowerSimulations:
    open_store,
    HdfSimulationStore,
    HDF_FILENAME,
    SimulationStoreParams,
    ModelStoreParams,
    SimulationModelStoreRequirements,
    CacheFlushRules,
    KiB,
    MiB,
    STORE_CONTAINER_VARIABLES,
    initialize_problem_storage!,
    add_rule!,
    write_result!,
    read_result,
    has_dirty,
    get_cache_hit_percentage

function _initialize!(store, sim, variables, model_defs, cache_rules)
    models = OrderedDict{Symbol, ModelStoreParams}()
    model_reqs = Dict{Symbol, SimulationModelStoreRequirements}()
    num_param_containers = 0
    for model in keys(model_defs)
        execution_count = model_defs[model]["execution_count"]
        horizon = model_defs[model]["horizon"]
        num_rows = execution_count * sim["num_steps"]
        resolution = model_defs[model]["resolution"]
        interval = model_defs[model]["interval"]

        model_params = ModelStoreParams(
            execution_count,
            IS.time_period_conversion(horizon),
            IS.time_period_conversion(interval),
            IS.time_period_conversion(resolution),
            model_defs[model]["base_power"],
            model_defs[model]["system_uuid"],
        )
        reqs = SimulationModelStoreRequirements()
        horizon_count = horizon ÷ resolution
        for (key, array) in model_defs[model]["variables"]
            reqs.variables[key] = Dict(
                "columns" => model_defs[model]["names"],
                "dims" =>
                    (horizon_count, length(model_defs[model]["names"][1]), num_rows),
            )
            keep_in_cache = variables[key]["keep_in_cache"]
            add_rule!(cache_rules, model, key, keep_in_cache)
        end

        models[model] = model_params
        model_reqs[model] = reqs
        num_param_containers += length(reqs.variables)
    end

    params = SimulationStoreParams(
        sim["initial_time"],
        sim["step_resolution"],
        sim["num_steps"],
        models,
        # Emulation Model Store requirements. No tests yet
        OrderedDict(
            :Emulator => ModelStoreParams(
                100, # Num Executions
                IS.time_period_conversion(Hour(1)),
                IS.time_period_conversion(Minute(5)), # Interval
                IS.time_period_conversion(Minute(5)), # Resolution
                100.0,
                Base.UUID("4076af6c-e467-56ae-b986-b466b2749572"),
            ),
        ),
    )
    em_reqs = SimulationModelStoreRequirements()
    initialize_problem_storage!(store, params, model_reqs, em_reqs, cache_rules)
    return
end

function _run_sim_test(path, sim, variables, model_defs, cache_rules, seed)
    rng = MersenneTwister(seed)
    open_store(HdfSimulationStore, path, "w") do store
        sim_time = sim["initial_time"]
        _initialize!(store, sim, variables, model_defs, cache_rules)
        for _ in 1:sim["num_steps"]
            for model in keys(model_defs)
                model_time = sim_time
                for i in 1:model_defs[model]["execution_count"]
                    for key in keys(variables)
                        data = rand(rng, size(model_defs[model]["variables"][key])...)
                        columns = model_defs[model]["names"]
                        write_result!(
                            store,
                            model,
                            key,
                            model_time,
                            model_time,
                            Containers.DenseAxisArray(
                                permutedims(data),
                                string.(only(columns)),
                                1:size(data)[1],
                            ),
                        )
                        _verify_data(data, store, model, key, model_time, columns)
                    end

                    model_time += model_defs[model]["resolution"]
                end
            end

            sim_time += sim["step_resolution"]
        end

        for output_cache in values(store.cache.data)
            if PSI.should_keep_in_cache(output_cache)
                @test get_cache_hit_percentage(output_cache) == 100.0
            else
                @test get_cache_hit_percentage(output_cache) < 100.0
            end
        end

        flush(store)
        @test !has_dirty(store.cache)
    end
end

function _verify_read_results(path, sim, variables, model_defs, seed)
    rng = MersenneTwister(seed)
    open_store(HdfSimulationStore, path, "r") do store
        sim_time = sim["initial_time"]
        for _ in 1:sim["num_steps"]
            for model in keys(model_defs)
                model_time = sim_time
                for i in 1:model_defs[model]["execution_count"]
                    for key in keys(variables)
                        data = rand(rng, size(model_defs[model]["variables"][key])...)
                        columns = model_defs[model]["names"]
                        _verify_data(data, store, model, key, model_time, columns)
                    end

                    model_time += model_defs[model]["resolution"]
                end
            end

            sim_time += sim["step_resolution"]
        end

        for output_cache in values(store.cache.data)
            @test get_cache_hit_percentage(output_cache) == 0.0
        end
    end
end

function _verify_data(expected, store, model, name, time, columns::Tuple{Vector{Symbol}})
    expected_df = DataFrames.DataFrame(expected, columns[1])
    df = read_result(DataFrames.DataFrame, store, model, name, time)
    @test expected_df == df
end

@testset "Test SimulationStore 2-d arrays" begin
    sim = Dict(
        "initial_time" => Dates.DateTime("2020-01-01T00:00:00"),
        "step_resolution" => Dates.Hour(24),
        "num_steps" => 50,
    )
    variables = Dict(
        PSI.VariableKey(ActivePowerVariable, ThermalStandard) =>
            Dict("keep_in_cache" => true),
        PSI.VariableKey(ActivePowerVariable, RenewableDispatch) =>
            Dict("keep_in_cache" => true),
        PSI.VariableKey(ActivePowerVariable, InterruptiblePowerLoad) =>
            Dict("keep_in_cache" => false),
        PSI.VariableKey(ActivePowerVariable, RenewableNonDispatch) =>
            Dict("keep_in_cache" => false),
    )
    model_defs = OrderedDict(
        :ED => Dict(
            "execution_count" => 24,
            "horizon" => Hour(12),
            "names" => ([:dev1, :dev2, :dev3, :dev4, :dev5],),
            "variables" => Dict(x => ones(12, 5) for x in keys(variables)),
            "interval" => Dates.Hour(1),
            "resolution" => Dates.Hour(1),
            "base_power" => 100.0,
            "system_uuid" => Base.UUID("4076af6c-e467-56ae-b986-b466b2749572"),
        ),
        :UC => Dict(
            "execution_count" => 1,
            "horizon" => Hour(24),
            "names" => ([:dev1, :dev2, :dev3],),
            "variables" => Dict(x => ones(24, 3) for x in keys(variables)),
            "interval" => Dates.Hour(1),
            "resolution" => Dates.Hour(1),
            "base_power" => 100.0,
            "system_uuid" => Base.UUID("4076af6c-e467-56ae-b986-b466b2749572"),
        ),
    )
    cache_rules = CacheFlushRules(; max_size = 1 * MiB, min_flush_size = 4 * KiB)

    path = mktempdir()
    # Use this seed to produce the same randomly generated arrays for write and verify.
    seed = 1234
    _run_sim_test(path, sim, variables, model_defs, cache_rules, seed)
    _verify_read_results(path, sim, variables, model_defs, seed)
end

@testset "Test OptimizationOutputCache" begin
    key = PSI.OptimizationResultCacheKey(
        :ED,
        PSI.VariableKey(ActivePowerVariable, InterruptiblePowerLoad),
    )
    cache = PSI.OptimizationOutputCache(key, PSI.CacheFlushRule(true))
    @test !PSI.has_clean(cache)
    @test !PSI.is_dirty(cache, Dates.now())

    timestamp1 = Dates.DateTime("2020-01-01T00:00:00")
    timestamp2 = Dates.DateTime("2020-01-01T01:00:00")
    timestamp3 = Dates.DateTime("2020-01-01T02:00:00")
    timestamp4 = Dates.DateTime("2020-01-01T03:00:00")
    PSI.add_result!(cache, timestamp1, ones(2), false)
    @test PSI.is_dirty(cache, timestamp1)
    PSI.add_result!(cache, timestamp2, ones(2), false)
    @test PSI.is_dirty(cache, timestamp2)

    @test_throws IS.InvalidValue PSI.add_result!(cache, timestamp2, ones(2), false)

    @test length(cache.data) == 2
    @test length(cache.dirty_timestamps) == 2

    popfirst!(cache.dirty_timestamps)
    @test !PSI.is_dirty(cache, timestamp1)
    @test PSI.has_clean(cache)
    @test length(cache.data) == 2
    @test length(cache.dirty_timestamps) == 1

    PSI.add_result!(cache, timestamp3, ones(2), false)
    @test length(cache.data) == 3
    @test length(cache.dirty_timestamps) == 2

    PSI.add_result!(cache, timestamp4, ones(2), true)
    @test length(cache.data) == 3
    @test length(cache.dirty_timestamps) == 3

    popfirst!(cache.dirty_timestamps)
    @test PSI.has_clean(cache)

    empty!(cache.dirty_timestamps)
    empty!(cache)
    @test isempty(cache.data)
    @test isempty(cache.dirty_timestamps)

    PSI.add_result!(cache, timestamp1, ones(2), false)
    PSI.add_result!(cache, timestamp2, ones(2), false)
    PSI.discard_results!(cache, [timestamp1, timestamp2])
    @test isempty(cache.data)
end

# TODO: test optimizer stats
# TODO: unit tests of individual functions, size checks
# TODO: profiling of memory performance and GC

const _SPARSE_KEY = PSI.VariableKey(ActivePowerVariable, ThermalStandard)
const _SPARSE_INITIAL_TIME = Dates.DateTime("2020-01-01T00:00:00")

# An HDF store with one decision model, :UC, whose one variable `_SPARSE_KEY` is allocated
# from the sparse `allocated` result over `horizon` hourly steps.
function _sparse_hdf_store(f, allocated::SparseAxisArray, horizon::Int)
    model_params = ModelStoreParams(
        1,
        IS.time_period_conversion(Hour(horizon)),
        IS.time_period_conversion(Hour(horizon)),
        IS.time_period_conversion(Hour(1)),
        100.0,
        Base.UUID("4076af6c-e467-56ae-b986-b466b2749572"),
    )
    reqs = SimulationModelStoreRequirements()
    reqs.variables[_SPARSE_KEY] = PSI._calc_dimensions(allocated, _SPARSE_KEY, 1, horizon)
    params = SimulationStoreParams(
        _SPARSE_INITIAL_TIME,
        Hour(horizon),
        1,
        OrderedDict(:UC => model_params),
        OrderedDict{Symbol, ModelStoreParams}(),
    )
    rules = CacheFlushRules(; max_size = 1 * MiB, min_flush_size = 4 * KiB)
    add_rule!(rules, :UC, _SPARSE_KEY, false)
    open_store(HdfSimulationStore, mktempdir(), "w") do store
        initialize_problem_storage!(
            store,
            params,
            Dict(:UC => reqs),
            SimulationModelStoreRequirements(),
            rules,
        )
        f(store)
    end
    return
end

_write_sparse!(store, data) =
    write_result!(store, :UC, _SPARSE_KEY, _SPARSE_INITIAL_TIME, _SPARSE_INITIAL_TIME, data)
_read_sparse(store) =
    read_result(DataFrames.DataFrame, store, :UC, _SPARSE_KEY, _SPARSE_INITIAL_TIME)

@testset "A sparse result with no entry at the last step reads back at full horizon" begin
    array = SparseAxisArray(Dict(("a", t) => Float64(t) for t in 1:3))
    _sparse_hdf_store(array, 4) do store
        _write_sparse!(store, IOM._to_dense_output(array, 1:4))
        df = _read_sparse(store)
        @test DataFrames.nrow(df) == 4
        @test df.a[1:3] == [1.0, 2.0, 3.0]
        @test isnan(df.a[4])
    end
end

@testset "A sparse result with numeric key elements keeps each value under its own column" begin
    # Tuple order puts 2 before 10; label order puts "x__10" before "x__2".
    array = SparseAxisArray(
        Dict(("x", n, t) => Float64(n) for n in (2, 10) for t in 1:3),
    )
    _sparse_hdf_store(array, 3) do store
        _write_sparse!(store, IOM._to_dense_output(array, 1:3))
        df = _read_sparse(store)
        @test all(==(2.0), df[!, "x__2"])
        @test all(==(10.0), df[!, "x__10"])
    end
end

@testset "A sparse result is not written to the HDF store without converting it" begin
    array = SparseAxisArray(Dict(("a", t) => 1.0 for t in 1:2))
    _sparse_hdf_store(array, 2) do store
        @test_throws MethodError _write_sparse!(store, array)
    end
end

@testset "A result whose columns differ from the allocated ones fails clearly" begin
    allocated = SparseAxisArray(Dict((name, t) => 1.0 for name in ("a", "b") for t in 1:2))
    window = SparseAxisArray(Dict(("a", t) => 1.0 for t in 1:2))
    _sparse_hdf_store(allocated, 2) do store
        @test_throws r"ActivePowerVariable__ThermalStandard.*b" _write_sparse!(
            store,
            IOM._to_dense_output(window, 1:2),
        )
    end
end

@testset "Emulator rows of every step read back" begin
    key = IOM.VariableKey(ActivePowerVariable, ThermalStandard)
    num_steps = 3
    num_rows = 4 * num_steps
    resolution = IS.time_period_conversion(Minute(15))
    params = SimulationStoreParams(
        DateTime("2024-01-01T00:00:00"),
        Hour(1),
        num_steps,
        OrderedDict{Symbol, ModelStoreParams}(),
        OrderedDict(
            :Emulator => ModelStoreParams(
                4,
                IS.time_period_conversion(Hour(1)),
                resolution,
                resolution,
                100.0,
                Base.UUID("4076af6c-e467-56ae-b986-b466b2749572"),
            ),
        ),
    )
    reqs = SimulationModelStoreRequirements()
    reqs.variables[key] = Dict("columns" => (["a", "b"],), "dims" => (num_rows, 2))
    open_store(HdfSimulationStore, mktempdir(), "w") do store
        initialize_problem_storage!(
            store,
            params,
            Dict{Symbol, SimulationModelStoreRequirements}(),
            reqs,
            CacheFlushRules(),
        )
        for row in 1:num_rows
            array = DenseAxisArray(reshape([row, 10.0 * row], 2, 1), ["a", "b"], 1:1)
            write_result!(store, :Emulator, key, row, DateTime("2024-01-01"), array)
        end
        read_row(row) = read_result(DenseAxisArray, store, :Emulator, key, row).data
        # Row 9 is the first row of the third step.
        @test read_row(9) == [9.0; 90.0;;]
        @test read_row(num_rows) == [12.0; 120.0;;]
        @test_throws "index = 13 cannot be larger than 12" read_row(13)
    end
end
