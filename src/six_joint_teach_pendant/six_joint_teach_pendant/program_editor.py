import json
from copy import deepcopy

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QSpinBox,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
)

from six_joint_teach_pendant.program_engine import ProgramEngine, ProgramError
from six_joint_teach_pendant.program_store import ProgramStore


class ProgramEditor(QWidget):
    program_changed = Signal(object)

    COMMANDS = (
        'MoveJ',
        'MoveL',
        'MoveC',
        'Wait',
        'WaitInput',
        'SetOutput',
        'SetVariable',
        'Loop',
        'If',
    )

    def __init__(self, parent=None):
        super().__init__(parent)
        self.nodes = []
        self._undo_stack = []
        self._items_by_path = {}
        self._item_locations = {}
        self._fields = {}

        layout = QVBoxLayout(self)
        palette = QHBoxLayout()
        self.command_selector = QComboBox()
        self.command_selector.addItems(self.COMMANDS)
        palette.addWidget(self.command_selector)
        self.add_root_button = QPushButton('Add')
        self.add_root_button.clicked.connect(self._add_root)
        palette.addWidget(self.add_root_button)
        self.branch_selector = QComboBox()
        self.branch_selector.addItem('Then branch', 'then')
        self.branch_selector.addItem('Else branch', 'else')
        palette.addWidget(self.branch_selector)
        self.add_child_button = QPushButton('Add Child')
        self.add_child_button.clicked.connect(self._add_child)
        palette.addWidget(self.add_child_button)
        for label, callback in (
            ('Duplicate', self._duplicate),
            ('Delete', self._delete),
            ('Up', lambda: self._move(-1)),
            ('Down', lambda: self._move(1)),
            ('Undo', self._undo),
            ('Save', self._save),
            ('Load', self._load),
        ):
            button = QPushButton(label)
            button.clicked.connect(callback)
            palette.addWidget(button)
        layout.addLayout(palette)

        self.tree = QTreeWidget()
        self.tree.setHeaderLabels(['Program command', 'Execution'])
        self.tree.currentItemChanged.connect(self._selection_changed)
        layout.addWidget(self.tree, 3)

        self.form = QFormLayout()
        layout.addLayout(self.form, 1)
        self.editor_status = QLabel('Add commands to create a program')
        layout.addWidget(self.editor_status)
        self._refresh_tree()

    def highlight(self, path):
        if path is None:
            for item in self._items_by_path.values():
                item.setText(1, '')
            return
        selected_path = path
        while selected_path and selected_path not in self._items_by_path:
            selected_path = selected_path.rpartition('.')[0]
        for item_path, item in self._items_by_path.items():
            item.setText(1, 'Running' if item_path == selected_path else '')
        if selected_path:
            self.tree.setCurrentItem(self._items_by_path[selected_path])

    def _new_node(self, command):
        defaults = {
            'MoveJ': {'waypoint': 'home'},
            'MoveL': {'waypoint': 'home'},
            'MoveC': {'via': 'via', 'waypoint': 'place'},
            'Wait': {'duration': 1.0},
            'WaitInput': {'name': 'plc_ready', 'value': True, 'timeout': 5.0},
            'SetOutput': {'name': 'gripper', 'value': False},
            'SetVariable': {'name': 'count', 'value': 0},
            'Loop': {'count': 1, 'body': []},
            'If': {
                'variable': 'count',
                'operator': '==',
                'value': 1,
                'then': [],
                'else': [],
            },
        }
        return {'type': command, **deepcopy(defaults[command])}

    def _add_root(self):
        self._push_undo()
        node = self._new_node(self.command_selector.currentText())
        self.nodes.append(node)
        self._refresh_tree(str(len(self.nodes) - 1))

    def _add_child(self):
        location = self._selected_location()
        if location is None:
            self.editor_status.setText('Select a Loop or If command first')
            return
        parent_list, index = location
        parent = parent_list[index]
        if parent['type'] == 'Loop':
            child_list = parent['body']
            path = f'{self._selected_path()}.0.{len(child_list)}'
        elif parent['type'] == 'If':
            branch = self.branch_selector.currentData()
            child_list = parent[branch]
            path = f'{self._selected_path()}.{branch}.{len(child_list)}'
        else:
            self.editor_status.setText('Only Loop and If commands can contain children')
            return
        self._push_undo()
        child_list.append(self._new_node(self.command_selector.currentText()))
        self._refresh_tree(path)

    def _duplicate(self):
        location = self._selected_location()
        if location is None:
            return
        parent_list, index = location
        self._push_undo()
        parent_list.insert(index + 1, deepcopy(parent_list[index]))
        self._refresh_tree(self._sibling_path(self._selected_path(), index + 1))

    def _delete(self):
        location = self._selected_location()
        if location is None:
            return
        parent_list, index = location
        self._push_undo()
        del parent_list[index]
        self._refresh_tree()

    def _move(self, direction):
        location = self._selected_location()
        if location is None:
            return
        parent_list, index = location
        target = index + direction
        if not 0 <= target < len(parent_list):
            return
        self._push_undo()
        parent_list[index], parent_list[target] = parent_list[target], parent_list[index]
        self._refresh_tree(self._sibling_path(self._selected_path(), target))

    def _undo(self):
        if not self._undo_stack:
            self.editor_status.setText('Nothing to undo')
            return
        self.nodes = self._undo_stack.pop()
        self._refresh_tree()

    def _push_undo(self):
        self._undo_stack.append(deepcopy(self.nodes))
        if len(self._undo_stack) > 100:
            del self._undo_stack[0]

    def _selected_path(self):
        item = self.tree.currentItem()
        if item is None:
            return ''
        return str(item.data(0, Qt.ItemDataRole.UserRole))

    def _selected_location(self):
        item = self.tree.currentItem()
        return None if item is None else self._item_locations.get(id(item))

    @staticmethod
    def _sibling_path(path, index):
        prefix, separator, _last = path.rpartition('.')
        return f'{prefix}{separator}{index}' if separator else str(index)

    def _refresh_tree(self, selected_path=None):
        self.tree.clear()
        self._items_by_path.clear()
        self._item_locations.clear()
        self._add_tree_nodes(self.nodes, None, '')
        if selected_path in self._items_by_path:
            self.tree.setCurrentItem(self._items_by_path[selected_path])
        elif self.tree.topLevelItemCount():
            self.tree.setCurrentItem(self.tree.topLevelItem(0))
        self._selection_changed(self.tree.currentItem(), None)
        self.program_changed.emit(deepcopy(self.nodes))

    def _add_tree_nodes(self, nodes, parent_item, prefix):
        for index, node in enumerate(nodes):
            path = f'{prefix}{index}'
            label = self._command_label(node)
            item = QTreeWidgetItem([label, ''])
            item.setData(0, Qt.ItemDataRole.UserRole, path)
            if parent_item is None:
                self.tree.addTopLevelItem(item)
            else:
                parent_item.addChild(item)
            self._items_by_path[path] = item
            self._item_locations[id(item)] = (nodes, index)
            if node['type'] == 'Loop':
                self._add_tree_nodes(node['body'], item, f'{path}.0.')
            elif node['type'] == 'If':
                then_item = QTreeWidgetItem(['Then', ''])
                item.addChild(then_item)
                self._add_tree_nodes(node['then'], then_item, f'{path}.then.')
                else_item = QTreeWidgetItem(['Else', ''])
                item.addChild(else_item)
                self._add_tree_nodes(node['else'], else_item, f'{path}.else.')

    @staticmethod
    def _command_label(node):
        command = node['type']
        details = ', '.join(
            f'{key}={value}'
            for key, value in node.items()
            if key not in ('type', 'body', 'then', 'else')
        )
        return command if not details else f'{command} ({details})'

    def _selection_changed(self, current, _previous):
        self._clear_form()
        if current is None or id(current) not in self._item_locations:
            return
        location = self._item_locations[id(current)]
        node = location[0][location[1]]
        self._editing_location = location
        command = node['type']
        if command in ('MoveJ', 'MoveL'):
            self._add_line_field('waypoint', node['waypoint'])
        elif command == 'MoveC':
            self._add_line_field('via', node['via'])
            self._add_line_field('waypoint', node['waypoint'])
        elif command == 'Wait':
            spin = QDoubleSpinBox()
            spin.setRange(0.0, ProgramEngine.MAX_WAIT_SECONDS)
            spin.setDecimals(2)
            spin.setValue(node['duration'])
            self._fields['duration'] = spin
            self.form.addRow('Duration (s)', spin)
        elif command == 'WaitInput':
            self._add_line_field('name', node['name'])
            value = QComboBox()
            value.addItem('False', False)
            value.addItem('True', True)
            value.setCurrentIndex(1 if node['value'] else 0)
            self._fields['value'] = value
            self.form.addRow('Input value', value)
            timeout = QDoubleSpinBox()
            timeout.setRange(0.01, ProgramEngine.MAX_WAIT_SECONDS)
            timeout.setDecimals(2)
            timeout.setValue(node['timeout'])
            self._fields['timeout'] = timeout
            self.form.addRow('Timeout (s)', timeout)
        elif command == 'SetOutput':
            self._add_line_field('name', node['name'])
            value = QComboBox()
            value.addItem('False', False)
            value.addItem('True', True)
            value.setCurrentIndex(1 if node['value'] else 0)
            self._fields['value'] = value
            self.form.addRow('Value', value)
        elif command == 'SetVariable':
            self._add_line_field('name', node['name'])
            self._add_line_field('value', json.dumps(node['value']))
        elif command == 'Loop':
            spin = QSpinBox()
            spin.setRange(1, ProgramEngine.MAX_LOOP_COUNT)
            spin.setValue(node['count'])
            self._fields['count'] = spin
            self.form.addRow('Iterations', spin)
        elif command == 'If':
            self._add_line_field('variable', node['variable'])
            operator = QComboBox()
            operator.addItems(sorted(ProgramEngine.COMPARISON_OPERATORS))
            operator.setCurrentText(node['operator'])
            self._fields['operator'] = operator
            self.form.addRow('Comparison', operator)
            self._add_line_field('value', json.dumps(node['value']))
        apply_button = QPushButton('Apply parameters')
        apply_button.clicked.connect(self._apply_parameters)
        self.form.addRow(apply_button)

    def _clear_form(self):
        self._fields = {}
        while self.form.count():
            item = self.form.takeAt(0)
            widget = item.widget()
            if widget is not None:
                widget.deleteLater()

    def _add_line_field(self, name, value):
        field = QLineEdit(str(value))
        self._fields[name] = field
        self.form.addRow(name, field)

    def _apply_parameters(self):
        location = getattr(self, '_editing_location', None)
        if location is None:
            return
        parent_list, index = location
        node = parent_list[index]
        before = deepcopy(self.nodes)
        try:
            for name, field in self._fields.items():
                if isinstance(field, QComboBox):
                    node[name] = field.currentData()
                elif isinstance(field, QDoubleSpinBox):
                    node[name] = field.value()
                elif isinstance(field, QSpinBox):
                    node[name] = field.value()
                elif name == 'value':
                    node[name] = json.loads(field.text())
                else:
                    node[name] = field.text()
            ProgramEngine.validate(self.nodes)
        except (json.JSONDecodeError, ProgramError, ValueError) as exc:
            self.nodes = before
            self.editor_status.setText(f'Invalid command parameters: {exc}')
            self._refresh_tree()
            return
        self._push_undo_snapshot(before)
        path = self._selected_path()
        self._refresh_tree(path)
        self.editor_status.setText('Command parameters updated')

    def _push_undo_snapshot(self, snapshot):
        self._undo_stack.append(snapshot)
        if len(self._undo_stack) > 100:
            del self._undo_stack[0]

    def _save(self):
        path, _ = QFileDialog.getSaveFileName(
            self, 'Save program', '', 'JSON files (*.json)'
        )
        if not path:
            return
        try:
            ProgramStore.save(path, self.nodes)
        except (OSError, ProgramError) as exc:
            self.editor_status.setText(f'Could not save program: {exc}')
            return
        self.editor_status.setText(f'Saved program to {path}')

    def _load(self):
        path, _ = QFileDialog.getOpenFileName(
            self, 'Load program', '', 'JSON files (*.json)'
        )
        if not path:
            return
        try:
            nodes = ProgramStore.load(path)
        except (OSError, ProgramError, ValueError) as exc:
            self.editor_status.setText(f'Could not load program: {exc}')
            return
        self._push_undo()
        self.nodes = nodes
        self._refresh_tree()
        self.editor_status.setText(f'Loaded program from {path}')
