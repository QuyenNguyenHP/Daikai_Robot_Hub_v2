"""MediaPipe option naming changed between the ARM64/Python 3.8 and PC wheels."""
import inspect


def recognizer_options(mp, model):
    option_type = mp.tasks.vision.GestureRecognizerOptions
    parameters = inspect.signature(option_type).parameters
    key = ('canned_gestures_classifier_options' if 'canned_gestures_classifier_options' in parameters
           else 'canned_gesture_classifier_options')
    options = {
        'base_options': mp.tasks.BaseOptions(model_asset_path=model),
        'running_mode': mp.tasks.vision.RunningMode.VIDEO,
        'num_hands': 2,
        key: mp.tasks.components.processors.ClassifierOptions(score_threshold=0.6),
    }
    return option_type(**options)
