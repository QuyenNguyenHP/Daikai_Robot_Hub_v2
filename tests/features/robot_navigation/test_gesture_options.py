import unittest
from types import SimpleNamespace

from backend.shared.vision.gesture_options import recognizer_options


class GestureOptionTests(unittest.TestCase):
    def test_old_and_new_mediapipe_classifier_names(self):
        def old_options(base_options, running_mode, num_hands, canned_gesture_classifier_options):
            return num_hands, canned_gesture_classifier_options

        def new_options(base_options, running_mode, num_hands, canned_gestures_classifier_options):
            return num_hands, canned_gestures_classifier_options

        for constructor in (old_options, new_options):
            mp = SimpleNamespace(tasks=SimpleNamespace(
                BaseOptions=lambda **values: values,
                vision=SimpleNamespace(GestureRecognizerOptions=constructor, RunningMode=SimpleNamespace(VIDEO='VIDEO')),
                components=SimpleNamespace(processors=SimpleNamespace(ClassifierOptions=lambda **values: values))))
            self.assertEqual(recognizer_options(mp, '/model.task'), (2, {'score_threshold': 0.6}))
