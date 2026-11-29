from tools.bench_pca9685 import LED0_ON_L, PCA9685, Bench, prescale, us_to_ticks


def make_board():
    writes = []
    board = PCA9685(write=writes.append)
    writes.clear()
    return board, writes


def test_50hz_prescale_and_ticks():
    assert prescale() == 121
    assert us_to_ticks(1500) == 307  # 1500 us of a 20 ms period
    assert us_to_ticks(1000) == 205
    assert us_to_ticks(2000) == 410


def test_limp_sets_the_full_off_bit():
    board, writes = make_board()
    board.pulse(2, None)
    assert writes == [[LED0_ON_L + 8, 0, 0, 0, 0x10]]


def test_moves_stay_inside_the_safe_window():
    board, writes = make_board()
    bench = Bench(board, 1200, 1800, sleep=lambda s: None)
    assert bench.move(0, 2400) == 1800
    assert bench.move(0, 500) == 1200
    assert "kept inside" in bench.run("0 2000")


def test_moves_ramp_instead_of_jumping():
    board, writes = make_board()
    bench = Bench(board, 1200, 1800, sleep=lambda s: None)
    bench.move(1, 1500)
    writes.clear()
    bench.move(1, 1800)
    offs = [w[3] | (w[4] << 8) for w in writes]
    assert len(offs) > 10
    assert max(b - a for a, b in zip(offs, offs[1:], strict=False)) <= 2  # no big jumps


def test_quit_path_leaves_everything_limp():
    board, writes = make_board()
    bench = Bench(board, 1200, 1800, sleep=lambda s: None)
    bench.run("c 0")
    bench.run("o")
    assert bench.pos[0] is None
    assert writes[-1] == [LED0_ON_L + 4 * 15, 0, 0, 0, 0x10]
