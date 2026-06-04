"""Qt worker objects for the USV ROSA GUI."""

from __future__ import annotations

from PyQt5.QtCore import QObject, pyqtSignal, pyqtSlot


class AgentWorker(QObject):
    """Run one Agent request off the GUI thread."""

    finished = pyqtSignal(str, str)
    failed = pyqtSignal(str, str)

    def __init__(self, agent, prompt: str):
        super().__init__()
        self.agent = agent
        self.prompt = prompt

    @pyqtSlot()
    def run(self) -> None:
        try:
            result = self.agent.invoke(self.prompt)
        except Exception as exc:
            self.failed.emit(self.prompt, f"{type(exc).__name__}: {exc}")
            return
        self.finished.emit(self.prompt, str(result))


class FunctionWorker(QObject):
    """Run a plain callable off the GUI thread."""

    finished = pyqtSignal(object)
    failed = pyqtSignal(str)

    def __init__(self, func, *args, **kwargs):
        super().__init__()
        self.func = func
        self.args = args
        self.kwargs = kwargs

    @pyqtSlot()
    def run(self) -> None:
        try:
            result = self.func(*self.args, **self.kwargs)
        except Exception as exc:
            self.failed.emit(f"{type(exc).__name__}: {exc}")
            return
        self.finished.emit(result)
