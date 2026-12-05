# PerLinkNet: Real-Time Classification of Concurrent Drone Links

A wideband counter-drone receiver sees many drone links at once. This design gives every detected link its own
classifier instance behind one shared front end, so the time to identify all links does not grow with their number.

## Architecture

- **Shared front end**: 128-channel polyphase filter bank (8 taps, 18-bit coefficients) and 128-point FFT, a spectral
  detector with 32 tracks, a gap gate, and a dispatcher that binds each track to a free instance in a fixed number of cycles.
- **Classifier instances** (N = 1 to 32), one of two kinds:
  - **PerLinkNet**: a convolutional network of 26,612 eight-bit parameters and 779,776 multiply-accumulate operations per
    window, on 8 MAC lanes; weights broadcast to all instances from one UltraRAM block.
  - **Template classifier**: 256-point FFT, base-2 log spectrum and a nearest-template search over 8,192 eight-bit
    templates (2,048 per drone, four channel banks, 80 UltraRAM blocks) streamed to all instances.
- One 245.76 MHz clock, AD9361 transceiver at 61.44 MS/s, analysis window 32,768 samples (533.3 µs).

## Results in the FPGA (AMD Zynq UltraScale+ XCZU15EG, TQ15EG board)

| Array | Instances | Identity ready after the window | Energy per link and window | On the board |
|---|---|---|---|---|
| Template | 32 | 358.6 µs | 42.8 µJ | 32 instances returned decisions equal to the fixed-point model |
| PerLinkNet | 16 | 403.6 µs | 46.6 µJ | full sample rate, every expected output record on 16 concurrent links, live link received and classified over the air |

Energy uses the Vivado dynamic power of the array. On UAVSig (four identical DJI M100 drones) the template classifier
reaches an accuracy of 0.937 on the two-drone protocol and 0.922 on scenarios absent from training.

## Contents

| Folder | What it holds |
|---|---|
| `rtl/perlinknet_array/` | Verilog of the front end and the PerLinkNet array, with the ROM files it loads (filter coefficients, twiddles, weights, requantization, sigmoid table) |
| `rtl/template_array/` | Verilog of the template array (build with `` `define P3_TPL ``, see `build_defines.txt`) and its ROM files |
| `rtl/board_wrapper/` | AXI wrapper and FIFOs that connect the array to the Zynq and the AD9361 (one wrapper per array) |
| `perlinknet_n16.zip` (Releases page) | Bitstream that ran the 16-instance PerLinkNet array, hardware handoff, constraints, timing and utilization reports |
| `template_n32.zip` (Releases page) | Bitstream that ran the 32-instance template array, hardware handoff, timing and utilization reports |
| `build/` | Vivado 2025.2 build Tcl and the radio pin patch for the vendor constraints |
| `sw/` | Board control program (`p3ctl`, C) for the Arm cores and the board run scripts |
| `figures/` | Figures |

## Building and running

**Bitstream (Vivado 2025.2).** The board design starts from the board vendor's AD9361 reference project
(Analog Devices HDL 2019_r2, `projects/fmcomms2/zcu102`), which is not included.

1. Apply the radio pin constraints: `patch -p1 -d <vendor_project>/projects/fmcomms2/zcu102 -i build/radio_ctrl_fix.patch`
2. Copy the array RTL (`rtl/perlinknet_array/` or `rtl/template_array/`) and `rtl/board_wrapper/` into one source folder.
   For the template array, add the lines of `rtl/template_array/build_defines.txt` to `p3_defs.vh`.
3. Run the build from the vendor project folder:
   `NODE_MHZ=245.76 PROJ_DIR=<vendor_project>/projects/fmcomms2/zcu102 SRC_DIR=<source_folder> OUT_DIR=<output_folder> IMPL_STRATEGY=Performance_ExplorePostRoutePhysOpt vivado -mode batch -source build/p3_build.tcl`

**Board program.** Cross-compile for the Arm cores:
`aarch64-linux-gnu-gcc -O2 -Wall -static -o p3ctl sw/p3ctl.c sw/p3hw_mmio.c sw/p3hw_rec.c -lm`.
The live receive command also links the Analog Devices no-OS AD9361 driver with `sw/radio_p3_tail.c`.

**On the board.** Set `PL0_REF_CTRL` to `0x01010F00` (100 MHz `pl_clk0`) before loading the `.bit.bin` with the FPGA manager,
then use `sw/run_p3_board.sh` (PerLinkNet array) or `sw/run_tpl_board.sh` (template array).

## Not included

The UAVSig recordings, the training code, the scripts that produce the figures, and the template table
(the 8,192 templates, which come from UAVSig training windows).

## Checksums

`SHA256SUMS` lists every file.

## Contact

Jose Ilton de Oliveira Filho, joseilton.deoliveirafilho@ku.ac.ae
