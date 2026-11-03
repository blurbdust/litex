#
# This file is part of LiteX.
#
# Copyright (c) 2026 blurbdust <blurbdust@gmail.com>
# SPDX-License-Identifier: BSD-2-Clause

import unittest
from types import SimpleNamespace

from migen import Module, Signal
from migen.fhdl.specials import Instance

from litex.build.altera import AlteraPlatform

from litex.soc.cores.ram.altera_uniphy_ddr3 import AlteraUniPHYDDR3, add_altera_uniphy_ddr3


def _ddr3_pads(dq_width=72, a_width=16, ba_width=3, with_dm=True):
    pads = SimpleNamespace(
        a       = Signal(a_width),
        ba      = Signal(ba_width),
        ras_n   = Signal(),
        cas_n   = Signal(),
        we_n    = Signal(),
        cs_n    = Signal(),
        cke     = Signal(),
        odt     = Signal(),
        reset_n = Signal(),
        dq      = Signal(dq_width),
        dqs_p   = Signal(dq_width//8),
        dqs_n   = Signal(dq_width//8),
        clk_p   = Signal(),
        clk_n   = Signal(),
    )
    if with_dm:
        pads.dm = Signal(dq_width//8)
    return pads


def _uniphy(device="5SGSMD5K1F40C1", **kwargs):
    platform = AlteraPlatform(device, [])
    params   = dict(
        pads         = _ddr3_pads(),
        rzq_pad      = Signal(),
        refclk       = Signal(),
        refclk_freq  = 125e6,
        mem_clk_freq = 800e6,
    )
    params.update(kwargs)
    return AlteraUniPHYDDR3(platform, **params)


class _FakeSoCBus:
    def __init__(self):
        self.slaves = {}

    def add_slave(self, name, slave, region, strip_origin=False, clock_domain=None):
        self.slaves[name] = SimpleNamespace(slave=slave, region=region,
            strip_origin=strip_origin, clock_domain=clock_domain)


class _FakeSoC(Module):
    mem_map = {"main_ram": 0x4000_0000}

    def __init__(self, platform):
        self.platform = platform
        self.bus      = _FakeSoCBus()

    def add_module(self, name, module):
        setattr(self.submodules, name, module)


class TestAlteraUniPHYDDR3(unittest.TestCase):
    def test_quarter_rate_ecc_geometry(self):
        ddr = _uniphy(ecc=True)

        # 64 data bits x 8 beats per AFI clock, 4 Gb x8 devices: 4 GiB in 512-bit words.
        self.assertEqual(ddr.data_width, 512)
        self.assertEqual(ddr.adr_width,  26)
        self.assertEqual(ddr.size,       4*1024**3)
        self.assertEqual(len(ddr.bus.writedata), 512)
        self.assertEqual(len(ddr.bus.address),   26)
        self.assertEqual(ddr.ip_params["MEM_DQ_WIDTH"],    72)
        self.assertEqual(ddr.ip_params["RATE"],            "Quarter")
        self.assertEqual(ddr.ip_params["CTL_ECC_ENABLED"], True)
        # The IP only accepts ECC with its CSR port enabled.
        self.assertEqual(ddr.ip_params["CTL_CSR_ENABLED"], True)

    def test_half_rate_geometry(self):
        ddr = _uniphy(pads=_ddr3_pads(dq_width=64), rate="half", mem_clk_freq=533e6)

        self.assertEqual(ddr.data_width, 256)
        self.assertEqual(ddr.adr_width,  27)
        self.assertEqual(ddr.size,       4*1024**3)
        self.assertEqual(ddr.ip_params["RATE"],            "Half")
        self.assertEqual(ddr.ip_params["CTL_CSR_ENABLED"], False)

    def test_config_overrides_defaults(self):
        ddr = _uniphy(config={"MEM_FORMAT": "UNBUFFERED_DIMM", "MEM_TCL": 11})

        self.assertEqual(ddr.ip_params["MEM_FORMAT"], "UNBUFFERED_DIMM")
        self.assertEqual(ddr.ip_params["MEM_TCL"],    11)

    def test_rejects_unsupported_configurations(self):
        with self.assertRaises(ValueError):
            _uniphy(device="5CSEMA5F31C6")
        with self.assertRaises(ValueError):
            _uniphy(pads=_ddr3_pads(dq_width=64), ecc=True)
        with self.assertRaises(AssertionError):
            _uniphy(rate="full")
        with self.assertRaises(AssertionError):
            _uniphy(max_burstcount=3)

    def test_tcl_sets_parameters_and_exports(self):
        tcl = _uniphy(ecc=True, max_burstcount=16).get_tcl()

        self.assertEqual("create_system uniphy_ddr3", tcl[1])
        self.assertIn("set_project_property DEVICE_FAMILY {Stratix V}",            tcl)
        self.assertIn("add_instance ddr3 altera_mem_if_ddr3_emif",                  tcl)
        self.assertIn("set_instance_parameter_value ddr3 {MEM_CLK_FREQ} {800.0}",   tcl)
        self.assertIn("set_instance_parameter_value ddr3 {REF_CLK_FREQ} {125.0}",   tcl)
        self.assertIn("set_instance_parameter_value ddr3 {AVL_MAX_SIZE} {16}",      tcl)
        self.assertIn("set_instance_parameter_value ddr3 {CTL_ECC_ENABLED} {true}", tcl)
        for export in ["pll_ref_clk", "afi_clk", "memory", "oct", "status", "avl", "csr", "avl_rdata_error", "ecc_interrupt"]:
            self.assertIn(f"set_interface_property {export} EXPORT_OF ddr3.{export}", tcl)
        self.assertEqual("save_system uniphy_ddr3.qsys", tcl[-1])

    def test_tcl_without_ecc_exports_no_csr(self):
        tcl = "\n".join(_uniphy().get_tcl())

        self.assertNotIn("EXPORT_OF ddr3.csr", tcl)
        self.assertNotIn("EXPORT_OF ddr3.avl_rdata_error", tcl)

    def test_finalize_registers_system_pin_assignments_and_instance(self):
        ddr = _uniphy(ecc=True, with_ctrl=True)
        ddr.finalize()

        toolchain = ddr.platform.toolchain
        self.assertIn("uniphy_ddr3", toolchain.qsys_systems)
        self.assertEqual(toolchain.pre_fit_commands, [
            "quartus_sta -t uniphy_ddr3/synthesis/submodules/uniphy_ddr3_ddr3_p0_pin_assignments.tcl {build_name}"])
        self.assertIn(
            "set_clock_groups -asynchronous -group [get_clocks {sys_clk}] -group [get_clocks {*uniphy_ddr3|ddr3|pll0|*}]",
            toolchain.additional_sdc_commands)
        instances = [s for s in ddr.get_fragment().specials if isinstance(s, Instance)]
        self.assertEqual(len(instances), 1)
        self.assertEqual(instances[0].of, "uniphy_ddr3")
        ports = {item.name for item in instances[0].items}
        for port in ["pll_ref_clk_clk", "afi_clk_clk", "memory_mem_dq", "memory_mem_dm", "oct_rzqin",
                     "avl_waitrequest_n", "avl_burstcount", "csr_address", "status_local_cal_success"]:
            self.assertIn(port, ports)

    def test_add_altera_uniphy_ddr3_maps_main_ram(self):
        ddr = _uniphy(ecc=True)
        soc = _FakeSoC(ddr.platform)

        add_altera_uniphy_ddr3(soc, ddr, size=0x4000_0000)

        main_ram = soc.bus.slaves["main_ram"]
        self.assertEqual(main_ram.region.origin, 0x4000_0000)
        self.assertEqual(main_ram.region.size,   0x4000_0000)
        self.assertTrue(main_ram.strip_origin)
        self.assertEqual(main_ram.clock_domain,  "uniphy")
        self.assertEqual(main_ram.slave.data_width, 512)

    def test_add_altera_uniphy_ddr3_checks_size(self):
        ddr = _uniphy(ecc=True)
        soc = _FakeSoC(ddr.platform)

        with self.assertRaises(ValueError):
            add_altera_uniphy_ddr3(soc, ddr, size=8*1024**3)


if __name__ == "__main__":
    unittest.main()
