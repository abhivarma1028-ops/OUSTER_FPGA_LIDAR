# KR260 run-book: lidar_axi_top (block design cell: lidar_axi_wrap) with AXI DMA

> **Note (2026-12-13):** this is the first plan, written before the board run. The board steps that were used are in `kr260_board_flow.md`, and the results are in `results_log.md`.

**Status: nothing in this run-book or in `vivado/` has been run.** Every Tcl line comes from the HFT scripts or from files in the Vivado install. Lines marked `# CHECK:` in the scripts are not confirmed. No timing, area or speed number exists for this design yet.

You run every Vivado step and the board. It follows the same KR260 flow as an earlier project of the author.

Fixed decisions: lidar registers at `0xA0000000` (4 KiB). AXI DMA registers at `0xA0010000` (64 KiB). PL clock 100 MHz. DMA buffers at physical `0x70000000`, 64 MiB.

## A. Free disk space

1. Run `df -h ~`.
2. Check the free space. The VM was at 96 % used (8.6 GB free) on 2026-12-09.
3. Choose the project folder. Default: `~/IPs/projects/lidar_kr260`.
4. If there is not enough space, set `PROJ_ROOT` to a bigger disk before step C1.
5. Delete old project folders you no longer need. Do this yourself.

## B. Out-of-context timing run (cheap first check)

1. Open a terminal.
2. Run `cd ~/lidar-fpga`.
3. Run `~/Xilinx/2025.2/Vivado/bin/vivado -mode batch -source vivado/ooc_timing.tcl`.
4. To change the clock, edit nothing. In the GUI Tcl Console run `set CLK_NS 4.0` and then `source vivado/ooc_timing.tcl`.
5. Wait for the line `ooc_timing: done`.
6. Open `vivado/reports/ooc_timing_summary.rpt`. Find the line `WNS(ns)`.
7. Open `vivado/reports/ooc_worst_paths.rpt` for the worst paths.
8. Open `vivado/reports/ooc_utilization.rpt` and `ooc_utilization_hier.rpt` for area.
9. This is synthesis only. It has no routing delay. A pass here is not a sign-off.
10. If you want place and route too, run `set RUN_PLACE 1` first.

Screenshots: OOC01 (timing summary file), OOC02 (utilization).

## C. Block design, synthesis, implementation, bitstream

1. Close other Vivado projects.
2. Open the Vivado 2025.2 GUI. Open the Tcl Console.
3. Run these lines (all optional except `source`):
   ```
   set PROJ_ROOT ~/IPs/projects
   set CLK_MHZ 100
   set USE_ILA 0
   source ~/lidar-fpga/vivado/build_lidar_kr260.tcl
   ```
4. Read the banner. It prints the project folder and the free disk space.
5. Wait for `==== lidar_kr260: project ready`.
6. If the script stops, read the error. Look for the `# CHECK:` line above it. See section I.
7. Open `lidar_ps.bd`. Click Regenerate Layout.
8. Open the Address Editor. Check: lidar `0xA000_0000` 4K, DMA `0xA001_0000` 64K, DMA masters to DDR LOW.
9. Run Synthesis with 2 jobs: `launch_runs synth_1 -jobs 2`.
10. Check that `enc_rom.mem` was found. Search the synthesis log for `readmem`. There must be no warning that the file is missing.
11. Run Implementation: `launch_runs impl_1 -jobs 2`.
12. Open the Implemented Design.
13. Run `report_timing_summary -name timing_lidar`.
14. Check in the report: WNS and WHS are not negative. "All user specified timing constraints are met" is shown. The failing endpoints count is 0.
15. Run `report_utilization -name util_lidar`. Run `report_cdc -name cdc_lidar`.
16. Generate the bitstream: `launch_runs impl_1 -to_step write_bitstream -jobs 2`.
17. Package the board app. Run in the Tcl Console:
    ```
    set APP_NAME lidar
    source ~/lidar-fpga/board/scripts/kr260_package_app.tcl
    ```
18. The folder `<project>/app/lidar/` has `lidar.bit.bin`, `lidar.dtbo`, `shell.json`.

Note: the HFT packaging script needs `~/lidar-fpga/board/scripts/kr260_app.dts.in`. It sets the PL clock to 100 MHz in the device tree. If you set `CLK_MHZ` to another value, edit the `assigned-clock-rates` line in a copy of that file first. # CHECK

## D. Put the bitstream on the board (same method as HFT)

The HFT flow uses `xmutil loadapp` on Ubuntu (the `ssh kr260` host in `~/.ssh/config`).

1. Run `bash ~/lidar-fpga/board/scripts/kr260_deploy.sh ~/IPs/projects/lidar_kr260/app/lidar`.
2. The script copies the three files to `/lib/firmware/xilinx/lidar/`.
3. The script runs `sudo xmutil unloadapp` and then `sudo xmutil loadapp lidar`.
4. Check that `xmutil listapps` shows `lidar` as loaded.
5. Copy the AFI helper: `scp ~/lidar-fpga/board/scripts/kr260_afi.py kr260:~/lidar/`.
6. On the board, once per boot, run as root: `sudo python3 -c "import kr260_afi; print(kr260_afi.set_hpm0_32bit())"`. It prints `(0xA00, 0x800)`. Without this, every register read returns 0 (HFT finding, 2026-10-05). Ask the app author whether `lidar_app` does this itself.
7. Quick check: read `0xA0000000`. It must be `0x4C494441`. Use `sudo devmem2 0xA0000000 w` if `devmem2` is installed, or the Python `mmap` method in `kr260_afi.py`.

## E. Reserve the DMA memory at 0x70000000 (Ubuntu on the KR260)

The board runs Ubuntu 24.04 (see the comment in `board/scripts/kr260_app.dts.in`). The HFT flow only maps PL registers. It never needed RAM through `/dev/mem`. **I am not sure the methods below work on your board. Test each one.**

Why a reservation is needed: `0x70000000` is inside normal Linux RAM. Linux can use that memory, and `/dev/mem` normally refuses to map RAM.

Method 1 (try first): cut Linux RAM with a kernel option.
1. On the board run `cat /proc/cmdline` and `sudo cat /proc/iomem | grep -i -E "ram|reserved"`. Save the output.
2. Add `mem=1792M` to the kernel command line. 1792 MiB = `0x70000000`. Linux then uses only `0x0` to `0x6FFFFFFF`.
3. On Ubuntu for the Kria this is normally done in `/etc/default/flash-kernel` (variable `LINUX_KERNEL_CMDLINE`) and then `sudo flash-kernel`. I am not sure this is the right file on your image. Check `/boot/firmware/` and `/boot/` for `cmdline.txt` or `boot.scr` first.
4. Reboot.
5. Check `cat /proc/cmdline` shows `mem=1792M`. Check `free -m` shows about 1.7 GB.
6. Warning: `mem=` removes ALL RAM above the limit, including the 2 GB window at `0x800000000`. The board then has about 1.75 GB.
7. Test: map `0x70000000` through `/dev/mem`, write a pattern, read it back. It must not fail with "Operation not permitted". If it fails, the kernel has `CONFIG_STRICT_DEVMEM` and still treats that range as RAM. Go to Method 2.

Method 2 (fallback): a `reserved-memory` node in the base device tree with `no-map`.
1. Decompile the running tree: `dtc -I fs -O dts /proc/device-tree > /tmp/base.dts`.
2. Add `reserved-memory { #address-cells=<2>; #size-cells=<2>; ranges; lidar_buf: buffer@70000000 { reg = <0x0 0x70000000 0x0 0x04000000>; no-map; }; };`.
3. Load it as the board's boot device tree. How to do that on the Kria Ubuntu image is the part I am not sure about. Do not use the `xmutil` overlay (`.dtbo`) for this: a runtime overlay cannot reserve memory that Linux already owns.

Do not use CMA or `dma_alloc` for this run. The address must be fixed.

## F. Build and run the ARM app

The app is in `sw/` (written by another engineer).

PC:
1. Run `cd ~/lidar-fpga`.
2. Run `python3 tools/make_board_pack.py`. It writes `lidar_pack.bin`.
3. Copy the sources and the pack: `scp -r sw lidar_pack.bin kr260:~/lidar/`.

Board:
1. Run `cd ~/lidar/sw && make`.
2. Run `sudo ./lidar_app --pack lidar_pack.bin --buf-phys 0x70000000`.
3. Check that the last line is `RESULT: PASS`.
4. A register read of 0 means the AFI step in section D was missed.
5. Shut the board down with `sudo shutdown -h now` before you remove power.

## G. ILA capture

1. Rebuild with `set USE_ILA 1` before `source build_lidar_kr260.tcl`. The ILA watches the 32-bit input stream (DMA to lidar) and the 64-bit output stream (lidar to DMA).
2. If the Tcl step fails, build without ILA. Then in the block design right-click each stream net, choose Debug, and run Connection Automation.
3. Run synthesis, implementation, bitstream. The `.ltx` file is written next to the `.bit`.
4. Load the bitstream through `xmutil` (section D). The ILA needs the same bitstream that Hardware Manager sees, so for ILA use JTAG programming from Hardware Manager with the `.bit` and `.ltx`. Open Target uses the KR260 USB (JTAG) connection.
5. Do NOT run `xmutil unloadapp` after JTAG programming.
6. Set the trigger on `tvalid == 1` of slot 0 (input) or slot 1 (output). Use trigger position 512.
7. Start the capture (Run Trigger). Run `lidar_app` on the board.
8. Save the waveform screenshot.
9. Remove the ILA for any later build.

Risk: JTAG programming and the Ubuntu FPGA manager can disagree. If the PS reads 0 after JTAG, reload through `xmutil` and use an ILA-built `.bit.bin`.

## H. Screenshot list

| # | Name | What |
|---|---|---|
| 1 | LID01_ooc_timing | OOC timing summary file (WNS line) |
| 2 | LID02_timing_summary | Implemented design: `report_timing_summary` |
| 3 | LID03_utilization | `report_utilization` (hierarchy view) |
| 4 | LID04_block_design | `lidar_ps.bd` after Regenerate Layout |
| 5 | LID05_address_editor | Address Editor: `0xA000_0000`, `0xA001_0000` |
| 6 | LID06_device_view | Device view of the implemented design |
| 7 | LID07_ila_waveform | ILA window with both streams |
| 8 | LID08_terminal_pass | Board terminal showing `RESULT: PASS` |
| 9 | LID09_board_photo | Photo of the KR260 with the power on (optional) |

## I. Troubleshooting

| Symptom | Likely cause | Action |
|---|---|---|
| `create_bd_cell -reference` fails for `lidar_axi_wrap` | module reference does not accept the string parameter, or a sub-file is missing | package `lidar_axi_wrap` (with all `rtl/` files) as an IP (Tools > Create and Package New IP), add it from the catalog |
| `lidar aclk ASSOCIATED_BUSIF` printed empty | port names not inferred as bus interfaces | in the BD, right-click the cell, set the interface associations by hand; or package as IP |
| Script error on a `CONFIG.` name | property name differs in 2025.2 | read the error, find the `# CHECK:` line, set the property in the GUI |
| Synthesis: `enc_rom.mem` not found, all points zero | `$readmemh` path | set parameter `ENC_ROM` to the absolute path; confirm the file is in Sources as a memory file |
| Every register reads 0 on the board | AFI width not set | section D step 6 |
| Read of `0xA0000000` is not `0x4C494441` | wrong bitstream loaded or address map | `xmutil listapps`; check Address Editor |
| Board hangs on first DMA access | DMA buffer inside Linux RAM, or PS HP0 port not enabled | section E; check `PSU__USE__S_AXI_GP2` in the PS customization |
| DMA error bits in the status register (decode error) | DMA address not in the PS DDR window | check the Address Editor shows DDR LOW for both DMA masters |
| S2MM never finishes | buffer length too small for the frame, or `tlast` missing | check the length the app programs; look at the ILA output stream |
| `mem=` has no effect | wrong boot configuration file | section E, check `/proc/cmdline` |
| `/dev/mem` mmap fails with EPERM | strict devmem | section E method 2 |
| Timing fails at 100 MHz or in the OOC run | long path in the core | read the worst-path report; send it to the RTL author |
| Out of memory in Vivado | too many jobs | use `-jobs 2`; run heavy jobs with `systemd-run --user` and a memory limit (HFT lesson) |
| Disk full during implementation | project on a full disk | section A; set `PROJ_ROOT` |
