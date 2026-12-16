import numpy as np

from resq_clue_resolver.rooms import RoomConfig, find_room

RES = 0.05


def blank(w, h):
    return np.full((int(round(h / RES)), int(round(w / RES))), -1, dtype=np.int8)


def rect(g, x0, x1, y0, y1, val):
    g[int(round(y0 / RES)):int(round(y1 / RES)), int(round(x0 / RES)):int(round(x1 / RES))] = val


def room_box(g, x0, x1, y0, y1, t=0.15):
    """Free interior [x0,x1]x[y0,y1] with walls of thickness t around it."""
    rect(g, x0 - t, x1 + t, y0 - t, y1 + t, 100)
    rect(g, x0, x1, y0, y1, 0)


def two_rooms(door):
    g = blank(11, 6)
    room_box(g, 0.5, 4.5, 0.5, 4.5)
    room_box(g, 4.65, 8.65, 0.5, 4.5)
    rect(g, 4.5, 4.65, 2.5 - door / 2, 2.5 + door / 2, 0)
    return g


def room_at(g, x, y):
    return find_room(g, RES, 0.0, 0.0, (x, y), RoomConfig())


def test_seed_room_is_separated_from_neighbour_by_narrow_doors():
    for door in (0.9, 1.0, 1.2):
        g = two_rooms(door)
        room, why = room_at(g, 2.5, 2.5)
        assert room is not None, (door, why)
        assert room.contains(2.5, 2.5) and room.contains(0.7, 0.7) and room.contains(4.3, 4.3)
        assert not room.contains(6.65, 2.5), door
        room_b, _ = room_at(g, 6.65, 2.5)
        assert room_b.contains(6.65, 2.5) and not room_b.contains(2.5, 2.5)


def test_corridor_with_a_room_off_it_returns_the_corridor():
    g = blank(12, 8)
    room_box(g, 0.5, 10.5, 0.5, 2.15)           # 1.65 m wide corridor
    room_box(g, 3.0, 7.0, 2.45, 6.45)
    rect(g, 4.0, 5.0, 2.15, 2.45, 0)            # door, 1.0 m wide
    room, why = room_at(g, 9.0, 1.3)
    assert room is not None, why
    assert room.contains(1.0, 1.3) and room.contains(10.0, 1.3)
    assert not room.contains(5.0, 4.5)


def test_tank_against_corridor_wall_does_not_cut_the_corridor():
    g = blank(12, 4)
    room_box(g, 0.5, 10.5, 0.5, 2.35)           # 1.85 m wide corridor
    rect(g, 5.0, 5.7, 0.5, 1.2, 100)            # 0.7 m tank on the south wall
    room, why = room_at(g, 5.35, 1.2)           # on its surface
    assert room is not None, why
    assert room.contains(0.8, 1.4) and room.contains(10.2, 1.4)


def test_box_in_the_middle_of_a_room_does_not_split_it():
    g = blank(8, 8)
    room_box(g, 0.5, 6.5, 0.5, 6.5)
    rect(g, 3.25, 3.75, 3.25, 3.75, 100)
    room, why = room_at(g, 1.5, 1.5)
    assert room is not None, why
    assert room.contains(1.0, 1.0) and room.contains(6.0, 6.0) and room.contains(3.5, 3.5)


def test_dotted_wall_still_separates_rooms():
    g = two_rooms(1.0)
    rect(g, 4.5, 4.65, 2.0, 3.0, 0)
    for y in range(int(round(0.5 / RES)), int(round(4.5 / RES))):
        g[y, int(round(4.5 / RES)):int(round(4.65 / RES))] = 100 if y % 3 == 0 else 0
    room, why = room_at(g, 2.5, 2.5)
    assert room is not None, why
    assert room.contains(2.5, 2.5) and not room.contains(6.65, 2.5)


def test_open_hall_and_unknown_map_are_rejected():
    g = blank(14, 14)
    room_box(g, 1.0, 11.0, 1.0, 11.0)
    room, why = room_at(g, 6.0, 6.0)
    assert room is None and "area" in why
    room, why = room_at(blank(6, 6), 3.0, 3.0)
    assert room is None and why
