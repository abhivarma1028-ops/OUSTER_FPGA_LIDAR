# KR260 board flow: from bitstream to RESULT: PASS (manual, 2026-12-11)

Replaces sections C, D and F of `kr260_runbook.md` for the GUI project `FPGA_LIDAR/FPGA_LIDAR.xpr`.
Section E (DMA memory) of the old run-book is still the method; phase 5 below sums it up.
Board: `ssh kr260` = ubuntu@192.168.10.2 (from the HFT bring-up).

Where to type: **[bash]** = Linux terminal on the VM. **[tcl]** = Vivado Tcl Console. **[board]** = after `ssh kr260`.

## Phase 0. Connect the board
1. Connect the USB cable (micro-USB, JTAG/UART) and the Ethernet cable you used for the HFT board run.
2. Connect the 12 V power. Switch on. Wait about 1 minute for Ubuntu to boot.
3. VMware: VM > Removable Devices: connect the Xilinx/FTDI USB device and the USB Ethernet adapter (if you use one) to this VM.
4. [bash] `ip -br addr` : an interface must show `192.168.10.1/24` (or the address you used before).
5. [bash] `ping -c 3 192.168.10.2` then `ssh kr260 hostname`.
6. Optional serial console: [bash] `sudo picocom -b 115200 /dev/ttyUSB1` (exit: Ctrl-A Ctrl-X).

## Phase 1. Prepare the project
1. [bash] `~/Xilinx/2025.2/Vivado/bin/vivado ~/lidar-fpga/FPGA_LIDAR/FPGA_LIDAR.xpr &`
2. Add Sources > Add or create design sources > Add Files: `rtl/axis_skid.sv`. Do not tick "copy into project".
3. Open the block design `lidar_ps`. If a banner says the module reference is out of date: click **Refresh Changed Modules**.
4. Double-click the lidar block (`lidar_axi_wrap_0`): set `PIPE_DSP = 1`, `OUT_SLICE = 1`. OK.
5. Double-click the Zynq block > Clock Configuration > Output Clocks > PL0: set **100 MHz**. OK.
   (The board's device tree always sets PL0 to 100 MHz. A design built at 200 MHz would also run, only slower,
   but the full system has not been built at 200 MHz yet. 100 MHz is the safe first light.)
6. Validate Design (F6): no errors. Save (Ctrl-S).
7. Sources > right-click `lidar_ps.bd` > Generate Output Products > Global > Generate.

## Phase 2. Bitstream
1. Flow Navigator > Run Synthesis (jobs 4). Wait for "Synthesis successfully completed".
2. Run Implementation. Wait.
3. Open Implemented Design. [tcl] `report_timing_summary -name timing_board`
   Check: WNS >= 0, WHS >= 0, "All user specified timing constraints are met". Screenshot.
4. Generate Bitstream. Wait for "Bitstream Generation successfully completed".

## Phase 3. Package the board app
1. [tcl] `set APP_NAME lidar`
2. [tcl] `source ~/lidar-fpga/board/scripts/kr260_package_app.tcl`
3. It prints `==== board app ready: .../FPGA_LIDAR/app/lidar`. The folder has `lidar.bit.bin`, `lidar.dtbo`, `shell.json`.

## Phase 4. Load it on the FPGA
1. [bash] `bash ~/lidar-fpga/board/scripts/kr260_deploy.sh ~/lidar-fpga/FPGA_LIDAR/app/lidar`
2. The last line shows `lidar` as the active slot.
3. [board] `sudo xmutil listapps` : `lidar` loaded. `cat /sys/kernel/debug/clk/clk_summary | grep pl0` (optional) : 100 MHz.

## Phase 5. DMA memory (once per board setup) -- SUPERSEDED 2026-12-11
The app now allocates its buffer from /dev/dma_heap/reserved (CMA) and finds the physical address itself.
0x70000000 is Linux RAM on this image (STRICT_DEVMEM=y), and the kernel options live in boot.scr.uimg.
Nothing to reserve. Old text kept below for the record.

1. [board] `cat /proc/cmdline` and `sudo cat /proc/iomem | grep -iE "ram|reserved"`. Send the output to Claude before you change anything.
2. Method 1 (old run-book E): kernel option `mem=1792M`, reboot, `free -m` shows about 1.7 GB.
3. After every reboot: repeat phase 4 (the app is not loaded at boot).

## Phase 6. Build and run the app -- UPDATED 2026-12-11: the board has no g++ and no internet.
Build on the PC: `sudo apt install -y g++-aarch64-linux-gnu` (once), `cd sw && make cross`,
`scp sw/lidar_app_arm64 lidar_pack.bin kr260:~/lidar/`, then on the board `sudo ./lidar_app_arm64 --pack lidar_pack.bin`.
Old steps below:
1. [bash] `cd ~/lidar-fpga && python3 tools/make_board_pack.py lidar_pack.bin`  (640 packets = 10 frames of the real recording)
2. [bash] `ssh kr260 "mkdir -p ~/lidar" && scp -r sw golden lidar_pack.bin kr260:~/lidar/`
3. [board] `cd ~/lidar/sw && make clean && make`  (`make clean`: the copied `model.o` is x86)
4. [board] register check first: `sudo ./lidar_app --pack ../lidar_pack.bin --packets 1 --dump-regs`
   The ID register at 0xA0000000 must read `0x4C494441` ("LIDA"). All zero = AFI step failed (the app sets it itself
   unless `--no-afi-fix`).
5. [board] full run: `sudo ./lidar_app --pack ../lidar_pack.bin --out points.bin`
6. Last line: `RESULT: PASS`. Screenshot.
7. Demos: `--drop 50` (lost-packet counter), `--inject-fault 5` (table parity fault).
8. [board] `sudo shutdown -h now` before you switch off.

## If something fails
| Symptom | First check |
|---|---|
| No ping | VMware USB/network connection, `ip -br addr`, cable in the PS Ethernet port used before |
| `xmutil loadapp` fails | `sudo dmesg | tail -30` |
| ID reads 0 | AFI not set; run without `--no-afi-fix` |
| ID wrong | wrong bitstream: `xmutil listapps`, address editor 0xA000_0000 |
| Hang at first DMA | buffer inside Linux RAM: phase 5 |
| `mmap` EPERM on 0x70000000 | strict devmem: old run-book E, method 2 |
| DMA timeout | `--dump-regs`, send the output |
