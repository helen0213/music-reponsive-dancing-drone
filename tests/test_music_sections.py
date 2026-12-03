"""Section detection checks using audio with known changes; no song files needed.

Run: PYTHONPATH=libraries/music_tools .venv/bin/python -m unittest discover \
    -s tests -p test_music_sections.py
"""

import unittest

import numpy as np

from music_tools.analyze import MAX_LABELS, MIN_SECTION_S, SR, _sections


def tone(frequency, seconds=8.0):
    t = np.arange(round(seconds * SR)) / SR
    return (0.2 * np.sin(2 * np.pi * frequency * t)).astype(np.float32)


class SectionTests(unittest.TestCase):
    def sections(self, audio):
        duration = len(audio) / SR
        sections = _sections(audio, SR, duration)
        self.assertEqual(sections[0][0], 0.0)
        self.assertAlmostEqual(sections[-1][1], duration, places=4)
        for start, end, label in sections:
            self.assertGreater(end, start)
            if len(sections) > 1:
                self.assertGreaterEqual(end - start, MIN_SECTION_S - 0.0001)
            self.assertIn(label, "ABC")
        for a, b in zip(sections, sections[1:]):
            self.assertEqual(a[1], b[0])
            self.assertNotEqual(a[2], b[2])
        return sections

    def test_steady_audio_does_not_require_extra_sections(self):
        rng = np.random.default_rng(7)
        for audio in (
            tone(220, 24),
            np.zeros(24 * SR, dtype=np.float32),
            rng.normal(0, 0.05, 24 * SR).astype(np.float32),
        ):
            with self.subTest(kind="silence" if not np.any(audio) else "steady"):
                self.assertEqual(self.sections(audio), [[0.0, 24.0, "A"]])

    def test_recurring_texture_reuses_its_label(self):
        a, b = tone(220), tone(1760)
        sections = self.sections(np.concatenate([a, b, a]))
        self.assertEqual([row[2] for row in sections], ["A", "B", "A"])
        self.assertAlmostEqual(sections[0][1], 8.0, delta=0.3)
        self.assertAlmostEqual(sections[1][1], 16.0, delta=0.3)

    def test_three_distinct_textures_are_not_limited_to_two_sections(self):
        sections = self.sections(np.concatenate([tone(220), tone(1760), tone(440)]))
        self.assertEqual([row[2] for row in sections], ["A", "B", "C"])

    def test_sustained_energy_change_is_detected(self):
        a = tone(220)
        sections = self.sections(np.concatenate([a * 0.1, a, a * 0.1]))
        self.assertEqual([row[2] for row in sections], ["A", "B", "A"])

    def test_regular_beats_are_not_section_changes(self):
        beat = tone(220, 0.15) * np.hanning(round(0.15 * SR))
        audio = np.zeros(24 * SR, dtype=np.float32)
        for start in np.arange(0, 24, 0.5):
            frame = round(start * SR)
            audio[frame:frame + len(beat)] += beat
        self.assertEqual(self.sections(audio), [[0.0, 24.0, "A"]])

    def test_brief_accent_is_not_a_new_section(self):
        audio = tone(220, 24)
        start = 12 * SR
        audio[start:start + round(0.15 * SR)] += tone(1760, 0.15)
        self.assertEqual(self.sections(audio), [[0.0, 24.0, "A"]])

    def test_changes_too_close_to_clip_edges_do_not_force_cuts(self):
        for audio in (
            np.concatenate([tone(1760, 3), tone(220, 21)]),
            np.concatenate([tone(220, 21), tone(1760, 3)]),
        ):
            self.assertEqual(self.sections(audio), [[0.0, 24.0, "A"]])

    def test_short_clip_still_has_one_complete_section(self):
        self.assertEqual(self.sections(tone(220, 1)), [[0.0, 1.0, "A"]])

    def test_overall_volume_does_not_change_the_sections(self):
        audio = np.concatenate([tone(220), tone(1760), tone(220)])
        original = self.sections(audio)
        quieter = self.sections(audio * 0.2)
        self.assertEqual([row[2] for row in original], [row[2] for row in quieter])
        for a, b in zip(original, quieter):
            self.assertAlmostEqual(a[0], b[0], delta=0.1)
            self.assertAlmostEqual(a[1], b[1], delta=0.1)

    def test_label_count_stays_compatible_with_existing_output(self):
        audio = np.concatenate([tone(110), tone(440), tone(1760), tone(3520)])
        sections = self.sections(audio)
        self.assertLessEqual(len({row[2] for row in sections}), MAX_LABELS)


if __name__ == "__main__":
    unittest.main()
