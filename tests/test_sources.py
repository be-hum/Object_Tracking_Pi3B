from embed_tracker.sources.synthetic import SyntheticSource


def test_synthetic_source_produces_bgr_frames_and_stops_at_max_frames():
    src = SyntheticSource(width=320, height=240, max_frames=3, fps=1000.0)
    src.start()
    frames = []
    while (pkt := src.read(timeout_s=0.1)) is not None:
        frames.append(pkt)
    src.stop()

    assert len(frames) == 3
    assert frames[0].image.shape == (240, 320, 3)
    assert frames[0].image.dtype.name == "uint8"
    assert frames[1].frame_id == 1
