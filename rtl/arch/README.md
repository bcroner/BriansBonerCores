Copies of bcroner/BriansArch at commit `f3e63ffdef4c8ce8c3a8e52df392613dad856263`
(`rtl/pkg`, `rtl/core/nand_operator.sv`, `rtl/core/nand_unit_256.sv`, `rtl/tile`, `rtl/io`,
`rtl/group/{benes_network,nand_unit_xbar,nand_group}.sv`), unchanged, so that the package
builds from this repository alone; `tools/*.hpp` are its group compiler (`sim/`). Change
them there, then copy them here. The die around them is `rtl/pkg/arch_die.sv`.
