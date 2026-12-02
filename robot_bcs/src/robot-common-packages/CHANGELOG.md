# Changelog

* Reverted objectPoint into the original mutable object. Kept new detection point.


## 1.0.8
Release highlights:

* Split objectPoint in 2 immutable objects: world coordinates (points) and camera coordinates (detections) - *Not backward compatible*

---

## 1.0.7
Release highlights:

* Added fields necessary to support SIM

---

## 1.0.6
Release highlights:

* Added Target ID to Trajectory.action
* Added Target Class to Trajectory.action

---

## 1.0.5 (2023-12-06)
Release highlights:

* Removed unused fields in objectPoint.msg
* Added missing changes from bcs

---

## 1.0.4 (2023-11-17)
Release highlights:

* Updated SLAM ID from uint16 to uint32

---

## 1.0.3 (2023-10-04)
Release highlights:

* Modified required files for drop along bcs branch
* Removed tag version from subtree file name to cleanup git history

---

## 1.0.2 (2023-08-23)
Release highlights:

* Added Home.action

---

## 1.0.1 (2023-07-26)
Release highlights:

* Added updatetag python script to easily update the tag of the subtree

---

## 1.0.0 (2023-07-24)
Release highlights:

* Added nexus_msgs package
* Added nexus_action_service_definition
