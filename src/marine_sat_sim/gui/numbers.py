"""One decimal policy for every number typed in the GUI (red team 1, RT1-05).

A typed number takes '.' or ',' as its one decimal separator, in every locale: '0.25' and '0,25' are 0.25, '13.96' is 13.96, '1e-5' is
1e-05. There is no thousands separator ('1.234' is 1.234, '1,234.5' and '1.234,5' are refused). Text that is not a number is never applied
silently: DecimalSpinBox emits `rejected` with the reason, the value stays, and announce() puts the reason in the message log and on the
Feedback label. parse_decimal is what the line edits (End [s], the Inspector) and the experiment wizard use.

A list of numbers (experiment wizard) is separated by ';', because ',' is a decimal separator: '7,5' is one value, '7,5; 8' is two, and '7, 5' or '0.3, 1.0'
cannot be read and are refused with the reason (parse_list).

A box with exact_decimals keeps what was typed: nothing is rounded. A value it cannot keep is refused by exact_problem, the rule a project file obeys too
(gui/project_check): more decimals than the box holds, or a non-zero value below 10^-exact_decimals, the smallest accepted one.

A typed text that is no value does not exist as a value: typed_state() says what the box holds now, with the reason, so the run gate never reports the
prefix keyboard tracking took on the way ('143' passes through '14').

CONSTANTS: none physical. COMPASS_TURN is the wrap of a compass bearing.
"""
from __future__ import annotations

import math
import re

from PySide6.QtCore import Signal
from PySide6.QtGui import QValidator
from PySide6.QtWidgets import QDoubleSpinBox, QToolTip

COMPASS_TURN = 360.
_NUMBER = re.compile(r'[+-]?(?:[0-9]+[.,]?[0-9]*|[.,][0-9]+)(?:[eE][+-]?[0-9]+)?')


def parse_decimal(text):
    """float of a typed number; ValueError with the reason otherwise (empty, not a number, thousands separator, not finite)."""
    if not isinstance(text, str):
        raise ValueError(f'{text!r} is not text')
    body = text.strip()
    if not body:
        raise ValueError('empty value')
    if not _NUMBER.fullmatch(body):
        raise ValueError(f'{body!r} is not a number: one decimal separator ("." or ","), no thousands separator')
    value = float(body.replace(',', '.'))
    if not math.isfinite(value):
        raise ValueError(f'{body!r} is not finite')
    return value


def parse_list(text, what='list'):
    """[float, ...] of a ';' separated list; ValueError naming the item otherwise. A ',' that could be a list separator is refused, never guessed."""
    if not isinstance(text, str) or not text.strip():
        raise ValueError(f'{what}: empty value')
    values = []
    for item in text.split(';'):
        body = item.strip()
        if re.search(r',\s', body):
            raise ValueError(f'{what}: {body!r} is ambiguous: "," is a decimal separator, values are separated by ";"')
        try:
            values.append(parse_decimal(body))
        except ValueError as exc:
            raise ValueError(f'{what}: {exc}; values are separated by ";"') from None
    return values


def exact_problem(value, decimals):
    """Why a box with exact_decimals = decimals cannot hold this value as it is; None when it can. 0 is a value (NOT DEFINED where the box says so)."""
    smallest = 10.**-decimals
    if value == 0.:
        return None
    if abs(value) < smallest*(1. - 1e-9):
        return f'{value:g} is below the smallest accepted value {format(smallest, f".{decimals}f")} (0 = none)'
    if not math.isclose(round(value, decimals), value, rel_tol=1e-12, abs_tol=0.):
        return f'{value!r} has more than {decimals} decimals'
    return None


def format_decimal(value):
    """The text a line edit shows for a value: shortest exact form with '.' (parse_decimal reads it back)."""
    return format(float(value), 'g') if abs(float(value)) < 1e15 else repr(float(value))


class DecimalSpinBox(QDoubleSpinBox):
    """QDoubleSpinBox that reads '.' and ',' as the decimal separator whatever the locale. Display keeps the locale's separator.
    compass=True: a bearing, 360 is read as 0. A typed text that is not a number, or lies outside the range, is rejected with a reason."""
    rejected = Signal(str)

    def __init__(self, parent=None, compass=False, empty_hint='', exact_decimals=None, shown_decimals=2):
        super().__init__(parent)
        self.compass = compass; self.empty_hint = empty_hint; self._committed = self.value(); self._edited = False
        self.exact_decimals = exact_decimals; self.shown_decimals = shown_decimals
        if exact_decimals is not None:
            self.setDecimals(exact_decimals)
        self.lineEdit().textEdited.connect(self._mark_edited)

    # ---------------------------------------------------------------- text <-> value
    def _body(self, text):
        prefix, suffix = self.prefix(), self.suffix()
        if prefix and text.startswith(prefix):
            text = text[len(prefix):]
        if suffix:
            if text.endswith(suffix):
                text = text[:-len(suffix)]
            else:
                for n in range(len(suffix) - 1, 0, -1):          # a suffix the user typed over
                    if text.endswith(suffix[:n]):
                        text = text[:-n]; break
        return self._without_units(text.strip())

    def _without_units(self, body):
        """'14 m/s' typed in a box that keeps its own ' m/s' after the digits: the shown unit is no error."""
        units = [word for word in (self.suffix().strip(), *self.suffix().split()) if word]
        changed = True
        while changed:
            changed = False
            for unit in units:
                if body.endswith(unit) and body[:-len(unit)].strip():
                    body = body[:-len(unit)].strip(); changed = True
        return body

    def _typed(self, text):
        """(value, None) or (None, reason) for the text of the edit."""
        body = self._body(text)
        special = self.specialValueText()
        if special and body == special.strip():
            return self.minimum(), None
        try:
            value = parse_decimal(body)
        except ValueError as exc:
            reason = str(exc)
            return None, reason + (f' — {self.empty_hint}' if self.empty_hint and not body else '')
        if self.exact_decimals is None:
            value = round(value, self.decimals())      # the box shows this many decimals: the value is what it shows (Qt keeps a typed 13.96 in a 1-decimal box)
        else:
            problem = exact_problem(value, self.exact_decimals)
            if problem:
                return None, problem
        if self.compass and value == COMPASS_TURN:
            value = 0.
        if value < self.minimum() or value > self.maximum():
            return None, f'{body} is outside {self.textFromValue(self.minimum())} … {self.textFromValue(self.maximum())}'
        return value, None

    def fixup(self, text):
        """Qt's fixup deletes the locale's group separator: in tr_TR '0.0000001' became 1 and '1.2.3' became 123 before the refusal could speak. A text is what was typed."""
        return text

    def valueFromText(self, text):
        value, _ = self._typed(text)
        return self.value() if value is None else value

    def textFromValue(self, value):
        if self.exact_decimals is None:
            return super().textFromValue(value)
        used = len(format(float(value), f'.{self.exact_decimals}f').rstrip('0').partition('.')[2])
        return self.locale().toString(float(value), 'f', max(self.shown_decimals, used))

    def typed_state(self):
        """(value, None) of what the box holds now, typed or not, or (None, reason) when the typed text is no value of this box."""
        if not self._edited or self.lineEdit() is None:
            return self.value(), None
        return self._typed(self.lineEdit().text())

    def typed_text(self):
        return self._body(self.lineEdit().text())

    def validate(self, text, pos):
        value, _ = self._typed(text)
        return (QValidator.State.Acceptable if value is not None else QValidator.State.Intermediate, text, pos)

    # ---------------------------------------------------------------- committed value, visible rejection
    def setValue(self, value):
        super().setValue(value); self._committed = self.value()

    def stepBy(self, steps):
        super().stepBy(steps); self._committed = self.value()

    def _mark_edited(self, _text=''):
        self._edited = True

    def _reject_if_invalid(self):
        """Enter / focus loss with a text that is no valid value: the reason is announced and the box returns to its last committed value. With keyboard
        tracking every acceptable prefix of the typing was already taken as a value ('400' passes '4' and '40'): that prefix must not stay."""
        edit = self.lineEdit()
        edited, self._edited = self._edited, False
        if edit is None or not edited:
            return False
        value, reason = self._typed(edit.text())
        if value is not None:
            return False
        kept = self._committed
        self.setValue(kept)
        text = f'{reason}; value kept {self.textFromValue(kept)}{self.suffix()}'
        QToolTip.showText(self.mapToGlobal(self.rect().bottomLeft()), 'REJECTED — ' + text, self)       # visible at the box even where nobody listens to `rejected`
        self.rejected.emit(text)
        return True

    def keyPressEvent(self, event):
        from PySide6.QtCore import Qt
        if event.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter):
            rejected = self._reject_if_invalid()
            super().keyPressEvent(event)
            if not rejected:
                self._committed = self.value()
        else:
            super().keyPressEvent(event)

    def focusOutEvent(self, event):
        rejected = self._reject_if_invalid()
        super().focusOutEvent(event)
        if not rejected:
            self._committed = self.value()


def announce(main, spin, label):
    """Reasons of a rejected typed value go to the message log and the Feedback label."""
    def show(reason):
        main.message('WARNING', f'{label}: {reason}')
        feedback = getattr(getattr(main, 'motion', None), 'feedback', None)
        if feedback is not None:
            feedback.show(f'{label} · REJECTED — {reason}', '#ff8f80', 5000)
    spin.rejected.connect(show)
