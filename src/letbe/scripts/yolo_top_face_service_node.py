#!/usr/bin/env python3
import threading

import cv2
import numpy as np
import rospkg
import rospy
from cv_bridge import CvBridge

from letbe.srv import RefineTopFace, RefineTopFaceResponse


class YoloTopFaceService:
    def __init__(self):
        self._bridge = CvBridge()
        self._model = None
        self._model_path = rospy.get_param("~vision/top_face_refine/yolo/model_path", "")
        self._imgsz = int(rospy.get_param("~vision/top_face_refine/yolo/imgsz", 320))
        self._conf = float(rospy.get_param("~vision/top_face_refine/yolo/conf", 0.25))
        self._lock = threading.Lock()

    def _resolve_ros_package_path(self, model_path):
        if not model_path:
            return model_path
        rospack = rospkg.RosPack()
        if model_path.startswith("package://"):
            rest = model_path[len("package://") :]
            package, _, suffix = rest.partition("/")
            package_path = rospack.get_path(package)
            return package_path if not suffix else f"{package_path}/{suffix}"
        if model_path.startswith("$(find "):
            close = model_path.find(")")
            if close >= 0:
                package = model_path[len("$(find ") : close]
                suffix = model_path[close + 1 :].lstrip("/")
                package_path = rospack.get_path(package)
                return package_path if not suffix else f"{package_path}/{suffix}"
        return model_path

    def _load_model(self, model_path):
        model_path = self._resolve_ros_package_path(model_path)
        if self._model is not None and self._model_path == model_path:
            return self._model
        if not model_path:
            raise RuntimeError("vision/top_face_refine/yolo/model_path is empty")
        from ultralytics import YOLO

        self._model = YOLO(model_path)
        self._model_path = model_path
        rospy.loginfo("loaded YOLO top-face model: %s", model_path)
        return self._model

    def _empty_mask_response(self, success, error_code, message, shape=None, confidence=0.0):
        if shape is None:
            shape = (1, 1)
        mask = np.zeros(shape[:2], dtype=np.uint8)
        return RefineTopFaceResponse(
            success=success,
            error_code=error_code,
            message=message,
            mask_roi=self._bridge.cv2_to_imgmsg(mask, encoding="mono8"),
            confidence=float(confidence),
        )

    def handle(self, request):
        try:
            image = self._bridge.imgmsg_to_cv2(request.image_roi, desired_encoding="bgr8")
            candidate = self._bridge.imgmsg_to_cv2(
                request.candidate_mask_roi, desired_encoding="mono8"
            )
        except Exception as exc:
            return self._empty_mask_response(False, "BAD_IMAGE", str(exc))

        if image.size == 0 or candidate.size == 0 or image.shape[:2] != candidate.shape[:2]:
            return self._empty_mask_response(False, "BAD_IMAGE", "empty or mismatched ROI images")

        try:
            model_path = request.model_path or self._model_path
            imgsz = int(request.imgsz) if int(request.imgsz) > 0 else self._imgsz
            conf = float(request.conf) if float(request.conf) > 0.0 else self._conf
            with self._lock:
                model = self._load_model(model_path)
                results = model.predict(
                    image,
                    imgsz=imgsz,
                    conf=conf,
                    retina_masks=True,
                    verbose=False,
                )
        except Exception as exc:
            return self._empty_mask_response(False, "YOLO_ERROR", str(exc), image.shape)

        result = results[0]
        if result.masks is None or result.boxes is None or len(result.boxes) == 0:
            return self._empty_mask_response(False, "NO_MASK", "YOLO returned no mask", image.shape)

        candidate_bool = candidate > 0
        confidences = result.boxes.conf.detach().cpu().numpy()
        best_index = -1
        best_score = -1.0
        best_conf = 0.0
        best_mask = None
        for index, confidence in enumerate(confidences):
            mask = result.masks.data[index].detach().cpu().numpy()
            mask = (mask > 0.5).astype(np.uint8) * 255
            if mask.shape[:2] != image.shape[:2]:
                mask = cv2.resize(mask, (image.shape[1], image.shape[0]), interpolation=cv2.INTER_NEAREST)
            overlap = int(np.logical_and(mask > 0, candidate_bool).sum())
            score = overlap * float(confidence)
            if score > best_score:
                best_score = score
                best_index = index
                best_conf = float(confidence)
                best_mask = mask

        if best_index < 0 or best_mask is None or best_score <= 0.0:
            return self._empty_mask_response(
                False, "NO_OVERLAP", "YOLO masks do not overlap the coarse candidate", image.shape
            )

        best_mask = np.where(candidate_bool, best_mask, 0).astype(np.uint8)
        return RefineTopFaceResponse(
            success=True,
            error_code="",
            message="ok",
            mask_roi=self._bridge.cv2_to_imgmsg(best_mask, encoding="mono8"),
            confidence=best_conf,
        )


def main():
    rospy.init_node("yolo_top_face_service_node")
    service_name = rospy.get_param(
        "~vision/top_face_refine/yolo/service_name", "/letbe/yolo_top_face_refine"
    )
    service = YoloTopFaceService()
    rospy.Service(service_name, RefineTopFace, service.handle)
    rospy.loginfo("YOLO top-face service ready: %s", service_name)
    rospy.spin()


if __name__ == "__main__":
    main()
