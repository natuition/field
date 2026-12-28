"""Stands for deployement/cameraCalibration.py, imported by the interface and also run as a program."""
import json


class CameraCalibration:

    def set_targets(self, path):
        pass

    def go_to_coins(self, smoothie, path):
        smoothie.custom_move_for(X=1, Y=1)

    def offset_calibration_step_move_with_distance_from_coins(self, smoothie, x, y):
        smoothie.custom_move_for(X=x, Y=y)


if __name__ == "__main__":
    with open("target_detection.jpg", "wb") as file:
        file.write(b"photo")
    print(json.dumps({"result": [True, None]}))
