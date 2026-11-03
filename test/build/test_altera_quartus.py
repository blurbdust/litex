import os
import tempfile
import unittest
from unittest import mock

from migen import ClockDomain, Memory, Module
from migen.fhdl.structure import _Fragment

from litex.build.generic_platform import Pins
from litex.build.altera import AlteraPlatform
from litex.build.altera.quartus import AlteraQuartusToolchain, _use_logic_style_on_small_async_read_memories


def _build_files(synth_tool="quartus_map", qsys=True, pre_fit_commands=()):
    platform = AlteraPlatform("5SGSMD5K1F40C1", [("clk", 0, Pins("M23")), ("led", 0, Pins("A11"))])
    dut      = Module()
    dut.clock_domains.cd_sys = ClockDomain()
    led = platform.request("led")
    dut.comb += dut.cd_sys.clk.eq(platform.request("clk"))
    dut.sync += led.eq(~led)
    if qsys:
        platform.toolchain.add_qsys_system("ipsys", ["package require qsys", "create_system ipsys"])
    platform.toolchain.pre_fit_commands += list(pre_fit_commands)
    with tempfile.TemporaryDirectory() as build_dir:
        platform.build(dut, build_dir=build_dir, build_name="top", run=False, synth_tool=synth_tool)
        with open(os.path.join(build_dir, "top.qsf")) as f:
            qsf = f.read()
        with open(os.path.join(build_dir, "build_top.sh")) as f:
            script = f.read()
        qsys_tcl = os.path.exists(os.path.join(build_dir, "ipsys.tcl"))
    return qsf, script, qsys_tcl


def _memory_fragment(depth=8, async_read=True, attr=None):
    memory = Memory(8, depth)
    memory.get_port(write_capable=True)
    memory.get_port(async_read=async_read)
    if attr is not None:
        memory.attr = set(attr)
    return memory, _Fragment(specials={memory})


class TestAlteraQuartus(unittest.TestCase):
    def test_ip_dir_is_none_when_quartus_is_not_found(self):
        with mock.patch("litex.build.altera.quartus.which", return_value=None):
            toolchain = AlteraQuartusToolchain()

        self.assertIsNone(toolchain.ip_dir)

    def test_ip_dir_uses_quartus_install_directory(self):
        quartus_map = "/opt/intelFPGA_lite/22.1/quartus/bin/quartus_map"

        with mock.patch("litex.build.altera.quartus.which", return_value=quartus_map):
            toolchain = AlteraQuartusToolchain()

        self.assertEqual("/opt/intelFPGA_lite/22.1/ip", toolchain.ip_dir)

    def test_small_async_read_memories_use_logic_style(self):
        memory, fragment = _memory_fragment()

        _use_logic_style_on_small_async_read_memories(fragment)

        self.assertIn(("ramstyle", "logic"), memory.attr)

    def test_sync_and_large_memories_keep_default_style(self):
        sync_memory, sync_fragment = _memory_fragment(async_read=False)
        large_memory, large_fragment = _memory_fragment(depth=64)

        _use_logic_style_on_small_async_read_memories(sync_fragment)
        _use_logic_style_on_small_async_read_memories(large_fragment)

        self.assertFalse(hasattr(sync_memory, "attr"))
        self.assertFalse(hasattr(large_memory, "attr"))

    def test_explicit_ramstyle_is_preserved(self):
        memory, fragment = _memory_fragment(attr={("ramstyle", "MLAB")})

        _use_logic_style_on_small_async_read_memories(fragment)

        self.assertEqual({("ramstyle", "MLAB")}, memory.attr)

    def test_standard_flow_generates_qsys_systems_before_synthesis(self):
        qsf, script, qsys_tcl = _build_files(synth_tool="quartus_map")

        self.assertTrue(qsys_tcl)
        self.assertIn("set_global_assignment -name QIP_FILE ipsys/synthesis/ipsys.qip", qsf)
        self.assertNotIn("QSYS_FILE", qsf)
        script_lines = script.splitlines()
        generate = script_lines.index("qsys-generate ipsys.qsys --synthesis=VERILOG --output-directory=ipsys")
        self.assertEqual("qsys-script --script=ipsys.tcl", script_lines[generate - 1])
        self.assertLess(generate, next(i for i, l in enumerate(script_lines) if l.startswith("quartus_map")))

    def test_pro_flow_keeps_qsys_file(self):
        qsf, script, _ = _build_files(synth_tool="quartus_syn")

        self.assertIn("set_global_assignment -name QSYS_FILE ipsys.qsys", qsf)
        self.assertIn("qsys-generate ipsys.qsys --synthesis=VERILOG\n", script)

    def test_no_qsys_system_runs_no_platform_designer(self):
        _, script, qsys_tcl = _build_files(qsys=False)

        self.assertFalse(qsys_tcl)
        self.assertNotIn("qsys-", script)

    def test_pre_fit_commands_run_between_synthesis_and_fit(self):
        _, script, _ = _build_files(pre_fit_commands=["quartus_sta -t pins.tcl {build_name}"])

        lines = [l for l in script.splitlines() if l.startswith("quartus_")]
        self.assertTrue(lines[0].startswith("quartus_map"))
        self.assertEqual("quartus_sta -t pins.tcl top", lines[1])
        # The fitter reads the settings again to apply what the commands assigned.
        self.assertTrue(lines[2].startswith("quartus_fit --read_settings_files=on "))

    def test_fit_uses_synthesis_settings_without_pre_fit_commands(self):
        _, script, _ = _build_files()

        self.assertIn("quartus_fit --read_settings_files=off ", script)


if __name__ == "__main__":
    unittest.main()
