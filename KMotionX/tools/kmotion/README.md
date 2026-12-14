# KMotion tool for Linux

The setup and troubleshooting screens of Dynomotion's KMotion.exe, for Linux: Digital I/O,
Axis and C Programs, in Python with Qt (PySide6) over KMotionX's library. It is one more
client of KMotionServer, so it works beside LinuxCNC's kmotion-motion or kmxWeb on the
same board; the board token serializes the commands.

    sudo apt install python3-pyside6.qtwidgets python3-pyside6.qtgui   # once
    make -C shim                 # builds ../../bin/libkmx_c.so (the make at the top of KMotionX does it too)
    python3 kmotion_tool.py

- `shim/kmx_c.cpp` is the only C++: an `extern "C"` layer over `CKMotionDLL` (open, console
  commands, the status block, compile/load, the console and error callbacks as queues).
- `kmx.py` loads it with ctypes and mirrors `MAIN_STATUS` field by field; the size is
  checked against the library's at load time, so a header change shows up immediately.
  `bit_state` / `bit_direction` know where every I/O bit lives in the status block, as
  `CDigitalPage` in KMotion.exe does.
- `io_screen.py`: the Digital I/O screen. Tabs as KMotion.exe's pages: bits 0-47, the Kogna's
  200-289 (Aux2/EX_IO with direction, differential inputs and outputs, opto outputs, RS485
  and ±15 V enables, HRPWM and SPI pins with their function/GPIO/I2C mux), virtual bits,
  Kanalog, SnapAmp. A click on State toggles the bit (`SetBit`/`ClearBit`), on Output flips
  the direction (`SetBitDirection`), the mux radios send `HRPWMSetMode`/`SPISetMode`. The
  status is read ten times a second in a thread.
- The Linux port's `MessageBox()` prints to the terminal and waits for Enter, which would
  freeze a GUI; the shim points the port's `mb_callback` at a handler that queues the text
  (it shows in the console dock as "error: ...") and answers OK, or No/Cancel to questions.
- `kmotion_tool.py`: the window, the status poller, the console dock. The board's `printf`
  output goes to the one client that last asked for it, so capturing it here takes it away
  from kmotion-motion: the checkbox in the console dock does that only on request.
  The title is KMotion.exe's: "KMotion - Connected - Kogna 192.168.113.100 - SN34" (a
  KFLOP shows its USB location ID, "KFLOP 0x...") or "KMotion - Disconnected", from the
  server's own view of the connection (`USBLocation()`, asked every poll without reaching the
  board); a Kogna's serial number comes from the server's board list (`ListLocations()`: each
  Kogna's IP followed by 0xFF000000 | serial).
- `icons/`: KMotion.exe's icon at six sizes (16-256). The 16 is its own art, a bold "DM", so
  the taskbar shows something readable; 32 and 48 are downscales of the 256 (KMotion.exe's own
  32 and 48 lose the red feedback arrow, and 48 is what the Xfce desktop draws). The window's class is
  `kmotion-tool`, so a launcher with `StartupWMClass=kmotion-tool` is tied to it.
  `../../desktop/install-desktop-icons.sh` installs such a launcher, with the icon, on the
  desktop and in the application menu.

- `axis_screen.py`: the Axis screen, 16 rows on a Kogna, 8 on a KFLOP: destination and
  position formatted as KMotion.exe does, Enable (`EnableAxis`/`DisableAxis`, parameters
  untouched), input and output modes from the status words, Done. The current gauges of the
  Windows screen (SnapAmp current sensing) are not there yet.
- `program_screen.py`: the C Programs screen. One file per thread 1-7, remembered between
  runs (QSettings); the editor with C highlighting; Compile (tcc67 for the connected board,
  the compiler's text below the editor, the cursor on the first error line), Download (Kill
  the thread, then LoadCoff), Run (Execute), All (the three in a row), Halt (Kill). The thread
  buttons turn green while their thread runs (ThreadActive). Open... searches by name as you
  type, in a folder and its subfolders (part of the name, either case, or a wildcard such as
  `*jog*.c`), as Windows' Open dialog does and Qt's does not; it starts in the thread's file's
  folder, the last folder searched or KMotionX's C Programs, and "Standard dialog..." gives the
  usual one. What KMotion.exe has beyond this:
  the TI compiler option, Find in Files, Go to Definition, reload on external modification.

- `config_screen.py`: the Config & Flash screen. One channel's settings as KMotion.exe's
  Config, Step Response and Filter screens hold them, in one form: modes (with the Step/Dir
  pulse mode and drive type packed into OutputChan0 the way `ConfigDlg` does it), input and
  output channels with gains and offsets, the tuning values, limit switch options (watch,
  polarity, bit numbers, action), soft limits, master/slave, backlash, motor values and the
  three IIR filters. Upload Channel reads them all from the board (the queries `Upload` in
  `StepDlg.cpp` makes), Download Channel writes them in the same order as
  `DownloadServoParams`, disabling an enabled axis first and re-enabling it at its
  destination afterwards; C Code -> Clipboard produces the `ch0->...=...;` lines of the
  Windows export, define names and number formats included. Flash: User Memory sends
  `FLASH` and waits for the board's Ready (up to 80 s), the Launch-on-Power-Up boxes send
  `SetStartupThread` and follow the status.
  The firmware buttons re-flash the board, the way KMotion.exe's Config screen does:
  New Version clears and re-loads the whole internal flash from a `.out` image (LoadCoff
  with pack-to-flash, then `ProgFlashImage`, up to 80 s under the token; on a Kogna it then
  offers to `reboot!`); Recovery on a KFLOP loads firmware into RAM over the USB boot loader
  for an un-bootable board (on a Kogna it shows the boot-jumper procedure instead, which is
  all KMotion.exe does there); Flash COM re-writes a Kogna's primary boot loader with TI's
  serial flash writer `sfh_OMAP-L138.exe` (a .NET program, so it needs `mono`:
  `sudo apt install mono-runtime`) over `/dev/ttyUSB*` with the board in UART boot mode.
  Status polling pauses while a flash owns the board.
- `console_screen.py`: the Console screen. A command goes out with echo and the board's
  reply lines are read back until its Ready, the way `CLogDlg::DoSend` works, with the
  token held so no other client interleaves; the board's own prompt line shows as well.
  Up/Down recall the history, Tab completes command names from `commands.txt` (169 names
  from the help's alphabetical list). Board printf output appears here too once the console
  is captured with the checkbox in the dock.
  **Test USB/Ethernet**, at the top, measures the link's throughput the way the button of that
  name does in the Windows C# example SimpleFormsCS: a counting pattern of 32-bit words goes
  into the board's gather buffer as hex text (`SetGatherHex`) and comes back (`GetGatherHex`),
  compared word by word; 1,000,000 words on a Kogna (256 a line), 100,000 on a KFLOP (8 a
  line). The two boxes show each direction as SimpleFormsCS does ("PC->KFLOP N=100000 Int32,
  Time=... sec, ...KBytes/sec": the hex text's bytes, 9 for each word), and the lines go to
  the screen's log. The timed loop is `kmx_link_test` in the shim, so Python is not in the
  measurement, and the upload's clock stops when the board has answered a `Version` sent
  behind the data (SimpleFormsCS stops at its last write). It overwrites the gather buffer
  and holds the board for each direction, so status polling pauses and other clients wait:
  do not run it while LinuxCNC runs. It cannot be stopped midway (the board counts the words in);
  a KFLOP on a VirtualBox USB 1.1 controller takes about a minute, nearly all of it upload.

Status: all five screens built and exercised against the Kogna (status, bit toggles,
compile, channel upload/download round trip, console sends). The specification is the
Windows source in `~/KMotionSrcKogna/KMotion/` (`Digital*Page.cpp`, `DigitalPage.cpp`,
`AxisDlg.cpp`, `ProgramDlg.cpp`, `ConfigDlg.cpp`, `StepDlg.cpp`, `FilterDlg.cpp`,
`logdlg.cpp`, `KMotion.rc`).
