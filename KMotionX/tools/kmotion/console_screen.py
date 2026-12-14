"""The Console screen: a command line to the board. A command goes out with echo and the
board's reply lines are read back until its "Ready", as KMotion.exe's console does it;
several commands on one line may be separated by semicolons. Up/Down recall the history,
Tab completes command names from commands.txt. Board printf output appears here as well
once the console is captured (the checkbox in the Console dock).

"Test USB/Ethernet" measures the link's throughput the way the button of that name does in
the Windows C# example SimpleFormsCS: a counting pattern of 32-bit words goes into the board's
gather buffer as hex text and comes back, and each direction's time and KBytes/sec are shown
(1,000,000 words on a Kogna, 100,000 on a KFLOP). See kmx_link_test in shim/kmx_c.cpp."""
from pathlib import Path
from PySide6.QtCore import Qt, QThread, Signal, QStringListModel, QTimer
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (QWidget, QVBoxLayout, QHBoxLayout, QPlainTextEdit, QLineEdit, QPushButton, QCompleter, QLabel,
                               QProgressDialog)
import kmx

NOT_TESTED = "Not Tested"


class LinkTest(QThread):
    """the throughput test, off the GUI thread: it holds the board for seconds"""
    begun = Signal(str, int)             # the board's name and the number of words, once the board type is known
    done = Signal(object)                # (board, words, rc, up_s, up_chars, down_s, down_chars, bad_word) or an error text

    def __init__(self, km):
        super().__init__()
        self.km = km

    def run(self):
        try:
            t = self.km.board_type()
            if t <= 0:
                self.done.emit("no board answers")
                return
            kflop = t != kmx.BOARD_TYPE_KOGNA
            name = kmx.BOARD_NAMES.get(t, "board")
            n, per_line = (100000, 8) if kflop else (1000000, 256)    # SimpleFormsCS's sizes; what the firmware reads a line
            self.begun.emit(name, n)
            self.done.emit((name, n) + tuple(self.km.link_test(n, per_line)))
        except kmx.KMotionError as e:
            self.done.emit(str(e))


class BusyDialog(QProgressDialog):
    """a progress window that stays until the work is over: the test cannot be abandoned midway"""

    def reject(self):                    # Esc
        pass

    def closeEvent(self, ev):            # the window's close button
        ev.ignore()


class Sender(QThread):
    reply = Signal(str, list)
    failed = Signal(str, str)

    def __init__(self, km, cmd):
        super().__init__()
        self.km, self.cmd = km, cmd

    def run(self):
        try:
            self.reply.emit(self.cmd, self.km.send_console(self.cmd))
        except kmx.KMotionError as e:
            self.failed.emit(self.cmd, str(e))


class HistoryLine(QLineEdit):
    def __init__(self):
        super().__init__()
        self.history = []
        self.pos = 0

    def remember(self, cmd):
        if cmd and (not self.history or self.history[-1] != cmd):
            self.history.append(cmd)
            self.history = self.history[-200:]
        self.pos = len(self.history)

    def keyPressEvent(self, ev):
        if ev.key() == Qt.Key_Up and self.history:
            self.pos = max(0, self.pos - 1)
            self.setText(self.history[self.pos])
            return
        if ev.key() == Qt.Key_Down and self.history:
            self.pos = min(len(self.history), self.pos + 1)
            self.setText(self.history[self.pos] if self.pos < len(self.history) else "")
            return
        super().keyPressEvent(ev)


class ConsoleScreen(QWidget):
    busy = Signal(bool)                  # True while the link test owns the board: the window pauses polling

    def __init__(self, km):
        super().__init__()
        self.km = km
        self.sender = None
        self.tester = None
        self.progress = None
        lay = QVBoxLayout(self)
        lay.setContentsMargins(4, 4, 4, 4)
        test = QHBoxLayout()
        self.test_btn = QPushButton("Test USB/Ethernet")
        self.test_btn.setToolTip("Measures the link's throughput: 32-bit words as hex text into the board's gather buffer and back\n"
                                 "(1,000,000 words on a Kogna, 100,000 on a KFLOP), as SimpleFormsCS's button does on Windows.\n"
                                 "It overwrites the gather buffer and holds the board while it runs:\n"
                                 "not while LinuxCNC or another program is working with the board.")
        self.test_btn.clicked.connect(self.on_test)
        test.addWidget(self.test_btn)
        self.test_up = QLineEdit(NOT_TESTED)
        self.test_down = QLineEdit(NOT_TESTED)
        for box in (self.test_up, self.test_down):
            box.setReadOnly(True)
            box.setAlignment(Qt.AlignCenter)
            test.addWidget(box, 1)
        lay.addLayout(test)
        self.test_timer = QTimer(self)
        self.test_timer.timeout.connect(self.on_test_progress)
        self.output = QPlainTextEdit()
        self.output.setReadOnly(True)
        self.output.setMaximumBlockCount(5000)
        font = QFont("monospace")
        font.setStyleHint(QFont.TypeWriter)
        self.output.setFont(font)
        lay.addWidget(self.output, 1)
        bar = QHBoxLayout()
        bar.addWidget(QLabel("Command:"))
        self.input = HistoryLine()
        self.input.setFont(font)
        self.input.returnPressed.connect(self.on_send)
        names = []
        p = Path(__file__).with_name("commands.txt")
        if p.exists():
            names = [l.strip() for l in p.read_text().splitlines() if l.strip()]
        comp = QCompleter(QStringListModel(names, self))
        comp.setCaseSensitivity(Qt.CaseInsensitive)
        comp.setCompletionMode(QCompleter.PopupCompletion)
        self.input.setCompleter(comp)
        bar.addWidget(self.input, 1)
        self.send_btn = QPushButton("Send")
        self.send_btn.clicked.connect(self.on_send)
        bar.addWidget(self.send_btn)
        clear = QPushButton("Clear")
        clear.clicked.connect(self.output.clear)
        bar.addWidget(clear)
        lay.addLayout(bar)

    def append(self, text):
        self.output.appendPlainText(text)

    def append_lines(self, lines):
        for l in lines:
            self.output.appendPlainText(l)

    def on_send(self):
        cmd = self.input.text().strip()
        if not cmd or self.sender is not None:
            return
        self.input.remember(cmd)
        self.input.clear()
        self.send_btn.setEnabled(False)
        self.sender = Sender(self.km, cmd)
        self.sender.reply.connect(self.on_reply)
        self.sender.failed.connect(self.on_failed)
        self.sender.finished.connect(self.on_finished)
        self.sender.start()

    def on_reply(self, cmd, lines):
        # the board echoes the command itself as the first line
        if not lines or lines[0].strip() != cmd:
            self.append("> " + cmd)
        self.append_lines(lines)

    def on_failed(self, cmd, msg):
        self.append(f"> {cmd}\n{msg}")

    def on_finished(self):
        self.sender = None
        self.send_btn.setEnabled(True)
        self.input.setFocus()

    # ---- the link's throughput ----
    def testing(self):
        return self.tester is not None

    def finish(self):
        """waits for a running test (the tool is quitting: the board connection must outlive it)"""
        if self.tester is not None:
            self.tester.wait()

    def on_test(self):
        if self.tester is not None:
            return
        self.test_btn.setEnabled(False)
        self.test_up.setText("testing...")
        self.test_down.setText("")
        self.progress = BusyDialog("Test USB/Ethernet: asking the board what it is...", None, 0, 0, self)
        self.progress.setWindowTitle("Test USB/Ethernet")
        self.progress.setWindowModality(Qt.WindowModal)
        self.progress.setMinimumDuration(0)
        self.progress.setAutoClose(False)
        self.progress.setAutoReset(False)
        self.progress.show()
        self.test_board, self.test_words = "board", 0
        self.busy.emit(True)
        self.tester = LinkTest(self.km)
        self.tester.begun.connect(self.on_test_begun)
        self.tester.done.connect(self.on_test_done)
        self.tester.start()
        self.test_timer.start(100)

    def on_test_begun(self, board, words):
        self.test_board, self.test_words = board, words
        self.progress.setRange(0, 2 * words)

    def on_test_progress(self):
        if self.progress is None or not self.test_words:
            return
        phase, words = self.km.link_progress()
        if phase == 1:
            self.progress.setLabelText(f"PC -> {self.test_board}: {words:,} of {self.test_words:,} words")
            self.progress.setValue(words)
        elif phase == 2:
            self.progress.setLabelText(f"{self.test_board} -> PC: {words:,} of {self.test_words:,} words")
            self.progress.setValue(self.test_words + words)

    def on_test_done(self, result):
        self.test_timer.stop()
        self.tester.wait()
        self.tester = None
        if self.progress is not None:
            self.progress.hide()
            self.progress.deleteLater()
            self.progress = None
        self.busy.emit(False)
        self.test_btn.setEnabled(True)
        if isinstance(result, str):
            up, down = "Test failed: " + result, NOT_TESTED
        else:
            board, n, rc, up_s, up_chars, down_s, down_chars, bad = result
            why = {1: "the board is busy or not connected (no token)", 2: "a write to the board failed",
                   3: "timed out reading from the board", 4: f"BAD DATA at word {bad}"}.get(rc % 10, f"error {rc}")
            rate = lambda chars, s: f"Time={s:.3f} sec, {chars / s / 1000.0:.0f}KBytes/sec" if s > 0 else "no time measured"
            uploaded = rc == 0 or rc == 4 or rc > 10      # the upload ran to its end: what failed was the download
            up = f"PC->{board} N={n} Int32, {rate(up_chars, up_s)}" if uploaded else f"PC->{board} failed: {why}"
            if rc == 0:
                down = f"{board}->PC N={n} Int32, {rate(down_chars, down_s)}"
            else:
                down = f"{board}->PC failed: {why}" if uploaded else NOT_TESTED
        self.test_up.setText(up)
        self.test_down.setText(down)
        self.append("Test USB/Ethernet: " + up)
        if down != NOT_TESTED:
            self.append("Test USB/Ethernet: " + down)
