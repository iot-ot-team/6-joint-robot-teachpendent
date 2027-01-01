from math import acos, atan2, ceil, cos, isfinite, pi, sin, sqrt

from six_joint_teach_pendant.program_engine import ProgramError


def circular_arc(
    start_position,
    via_position,
    target_position,
    start_quaternion,
    via_quaternion,
    target_quaternion,
    max_step=0.02,
):
    start = _vector(start_position, 3, 'start position')
    via = _vector(via_position, 3, 'via position')
    target = _vector(target_position, 3, 'target position')
    orientations = (
        _quaternion(start_quaternion),
        _quaternion(via_quaternion),
        _quaternion(target_quaternion),
    )
    if not isfinite(max_step) or max_step <= 0.0:
        raise ProgramError('MoveC max_step must be positive and finite')

    first = _subtract(via, start)
    second = _subtract(target, start)
    normal = _cross(first, second)
    normal_squared = _dot(normal, normal)
    if normal_squared < 1e-12:
        raise ProgramError('MoveC requires three distinct, non-collinear points')

    center_offset = _scale(
        _add(
            _scale(_cross(second, normal), _dot(first, first)),
            _scale(_cross(normal, first), _dot(second, second)),
        ),
        1.0 / (2.0 * normal_squared),
    )
    center = _add(start, center_offset)
    radius = _length(_subtract(start, center))
    normal_unit = _scale(normal, 1.0 / sqrt(normal_squared))
    basis_x = _scale(_subtract(start, center), 1.0 / radius)
    basis_y = _cross(normal_unit, basis_x)
    via_angle = _angle(_subtract(via, center), basis_x, basis_y)
    target_angle = _angle(_subtract(target, center), basis_x, basis_y)
    positive_via = via_angle % (2.0 * pi)
    positive_target = target_angle % (2.0 * pi)
    sweep = (
        positive_target
        if positive_via < positive_target
        else positive_target - 2.0 * pi
    )
    if abs(sweep) < 1e-9:
        raise ProgramError('MoveC arc has no measurable sweep')

    via_sweep = (
        positive_via
        if sweep > 0.0
        else positive_via - 2.0 * pi
    )
    segments_to_via = max(1, ceil(abs(via_sweep) * radius / max_step))
    segments_to_target = max(
        1, ceil(abs(sweep - via_sweep) * radius / max_step)
    )
    if segments_to_via + segments_to_target > 500:
        raise ProgramError('MoveC path exceeds the 500-segment safety limit')

    points = []
    for index in range(1, segments_to_via + 1):
        fraction = index / segments_to_via
        angle = via_sweep * fraction
        points.append(
            (
                _arc_position(center, basis_x, basis_y, radius, angle),
                _slerp(orientations[0], orientations[1], fraction),
            )
        )
    for index in range(1, segments_to_target + 1):
        fraction = index / segments_to_target
        angle = via_sweep + (sweep - via_sweep) * fraction
        points.append(
            (
                _arc_position(center, basis_x, basis_y, radius, angle),
                _slerp(orientations[1], orientations[2], fraction),
            )
        )
    return tuple(points)


def _vector(values, length, label):
    try:
        vector = tuple(float(value) for value in values)
    except (TypeError, ValueError) as exc:
        raise ProgramError(f'MoveC {label} must be numeric') from exc
    if len(vector) != length or any(not isfinite(value) for value in vector):
        raise ProgramError(f'MoveC {label} must have {length} finite values')
    return vector


def _quaternion(values):
    quaternion = _vector(values, 4, 'orientation')
    norm = _length(quaternion)
    if not isfinite(norm) or norm < 1e-6:
        raise ProgramError('MoveC orientation must be nonzero')
    return tuple(value / norm for value in quaternion)


def _angle(point, basis_x, basis_y):
    return atan2(_dot(point, basis_y), _dot(point, basis_x))


def _arc_position(center, basis_x, basis_y, radius, angle):
    return _add(
        center,
        _scale(
            _add(_scale(basis_x, cos(angle)), _scale(basis_y, sin(angle))),
            radius,
        ),
    )


def _slerp(first, second, fraction):
    dot = sum(left * right for left, right in zip(first, second))
    if dot < 0.0:
        second = tuple(-value for value in second)
        dot = -dot
    dot = max(-1.0, min(1.0, dot))
    if dot > 0.9995:
        result = tuple(
            left + fraction * (right - left)
            for left, right in zip(first, second)
        )
    else:
        angle = acos(dot)
        denominator = sin(angle)
        result = tuple(
            sin((1.0 - fraction) * angle) / denominator * left
            + sin(fraction * angle) / denominator * right
            for left, right in zip(first, second)
        )
    norm = _length(result)
    return tuple(value / norm for value in result)


def _add(first, second):
    return tuple(left + right for left, right in zip(first, second))


def _subtract(first, second):
    return tuple(left - right for left, right in zip(first, second))


def _scale(vector, factor):
    return tuple(value * factor for value in vector)


def _cross(first, second):
    return (
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    )


def _dot(first, second):
    return sum(left * right for left, right in zip(first, second))


def _length(vector):
    return sqrt(_dot(vector, vector))
