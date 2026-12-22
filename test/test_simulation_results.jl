@testset "A two-model run reads per model and has no emulator entry" begin
    c_sys5_hy_uc = PSB.build_system(PSITestSystems, "c_sys5_hy_uc")
    c_sys5_hy_ed = PSB.build_system(PSITestSystems, "c_sys5_hy_ed")
    sim = run_simulation(c_sys5_hy_uc, c_sys5_hy_ed, mktempdir())
    s = PA.load_simulation_outputs(get_outputs_folder(sim))
    @test PA.list_model_names(s) == ["UC", "ED"]
    uc = PA.get_model_outputs(s, "UC")
    ed = PA.get_model_outputs(s, "ED")
    key = PA.VariableName(ActivePowerVariable, ThermalStandard)
    @test nrow(PA.read_realized(uc, key; table_format = TableFormat.WIDE)) == 48
    @test nrow(PA.read_realized(ed, key; table_format = TableFormat.WIDE)) == 576
    @test PA.list_dataset_names(ed, PA.DualName) == ["CopperPlateBalanceConstraint__System"]
    @test sort(get_name.(PSY.get_components(ThermalStandard, uc))) ==
          sort(get_name.(PSY.get_available_components(ThermalStandard, c_sys5_hy_uc)))
end
