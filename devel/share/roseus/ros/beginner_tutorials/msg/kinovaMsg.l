;; Auto-generated. Do not edit!


(when (boundp 'beginner_tutorials::kinovaMsg)
  (if (not (find-package "BEGINNER_TUTORIALS"))
    (make-package "BEGINNER_TUTORIALS"))
  (shadow 'kinovaMsg (find-package "BEGINNER_TUTORIALS")))
(unless (find-package "BEGINNER_TUTORIALS::KINOVAMSG")
  (make-package "BEGINNER_TUTORIALS::KINOVAMSG"))

(in-package "ROS")
;;//! \htmlinclude kinovaMsg.msg.html


(defclass beginner_tutorials::kinovaMsg
  :super ros::object
  :slots (_time _jointPos _kinova_X _kinova_Xd _kinova_axis _kinova_axisd _gripperPos _torque ))

(defmethod beginner_tutorials::kinovaMsg
  (:init
   (&key
    ((:time __time) 0.0)
    ((:jointPos __jointPos) (make-array 7 :initial-element 0.0 :element-type :float))
    ((:kinova_X __kinova_X) (make-array 3 :initial-element 0.0 :element-type :float))
    ((:kinova_Xd __kinova_Xd) (make-array 3 :initial-element 0.0 :element-type :float))
    ((:kinova_axis __kinova_axis) (make-array 3 :initial-element 0.0 :element-type :float))
    ((:kinova_axisd __kinova_axisd) (make-array 3 :initial-element 0.0 :element-type :float))
    ((:gripperPos __gripperPos) 0.0)
    ((:torque __torque) (make-array 7 :initial-element 0.0 :element-type :float))
    )
   (send-super :init)
   (setq _time (float __time))
   (setq _jointPos __jointPos)
   (setq _kinova_X __kinova_X)
   (setq _kinova_Xd __kinova_Xd)
   (setq _kinova_axis __kinova_axis)
   (setq _kinova_axisd __kinova_axisd)
   (setq _gripperPos (float __gripperPos))
   (setq _torque __torque)
   self)
  (:time
   (&optional __time)
   (if __time (setq _time __time)) _time)
  (:jointPos
   (&optional __jointPos)
   (if __jointPos (setq _jointPos __jointPos)) _jointPos)
  (:kinova_X
   (&optional __kinova_X)
   (if __kinova_X (setq _kinova_X __kinova_X)) _kinova_X)
  (:kinova_Xd
   (&optional __kinova_Xd)
   (if __kinova_Xd (setq _kinova_Xd __kinova_Xd)) _kinova_Xd)
  (:kinova_axis
   (&optional __kinova_axis)
   (if __kinova_axis (setq _kinova_axis __kinova_axis)) _kinova_axis)
  (:kinova_axisd
   (&optional __kinova_axisd)
   (if __kinova_axisd (setq _kinova_axisd __kinova_axisd)) _kinova_axisd)
  (:gripperPos
   (&optional __gripperPos)
   (if __gripperPos (setq _gripperPos __gripperPos)) _gripperPos)
  (:torque
   (&optional __torque)
   (if __torque (setq _torque __torque)) _torque)
  (:serialization-length
   ()
   (+
    ;; float64 _time
    8
    ;; float32[7] _jointPos
    (* 4    7)
    ;; float64[3] _kinova_X
    (* 8    3)
    ;; float64[3] _kinova_Xd
    (* 8    3)
    ;; float64[3] _kinova_axis
    (* 8    3)
    ;; float64[3] _kinova_axisd
    (* 8    3)
    ;; float32 _gripperPos
    4
    ;; float32[7] _torque
    (* 4    7)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float64 _time
       (sys::poke _time (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float32[7] _jointPos
     (dotimes (i 7)
       (sys::poke (elt _jointPos i) (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
       )
     ;; float64[3] _kinova_X
     (dotimes (i 3)
       (sys::poke (elt _kinova_X i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[3] _kinova_Xd
     (dotimes (i 3)
       (sys::poke (elt _kinova_Xd i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[3] _kinova_axis
     (dotimes (i 3)
       (sys::poke (elt _kinova_axis i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[3] _kinova_axisd
     (dotimes (i 3)
       (sys::poke (elt _kinova_axisd i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float32 _gripperPos
       (sys::poke _gripperPos (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; float32[7] _torque
     (dotimes (i 7)
       (sys::poke (elt _torque i) (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
       )
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float64 _time
     (setq _time (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float32[7] _jointPos
   (dotimes (i (length _jointPos))
     (setf (elt _jointPos i) (sys::peek buf ptr- :float)) (incf ptr- 4)
     )
   ;; float64[3] _kinova_X
   (dotimes (i (length _kinova_X))
     (setf (elt _kinova_X i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     )
   ;; float64[3] _kinova_Xd
   (dotimes (i (length _kinova_Xd))
     (setf (elt _kinova_Xd i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     )
   ;; float64[3] _kinova_axis
   (dotimes (i (length _kinova_axis))
     (setf (elt _kinova_axis i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     )
   ;; float64[3] _kinova_axisd
   (dotimes (i (length _kinova_axisd))
     (setf (elt _kinova_axisd i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     )
   ;; float32 _gripperPos
     (setq _gripperPos (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; float32[7] _torque
   (dotimes (i (length _torque))
     (setf (elt _torque i) (sys::peek buf ptr- :float)) (incf ptr- 4)
     )
   ;;
   self)
  )

(setf (get beginner_tutorials::kinovaMsg :md5sum-) "aef6b569f53ed3af6d4185cdac52a173")
(setf (get beginner_tutorials::kinovaMsg :datatype-) "beginner_tutorials/kinovaMsg")
(setf (get beginner_tutorials::kinovaMsg :definition-)
      "float64 time
float32[7] jointPos
float64[3] kinova_X
float64[3] kinova_Xd
float64[3] kinova_axis
float64[3] kinova_axisd
float32 gripperPos
float32[7] torque 
")



(provide :beginner_tutorials/kinovaMsg "aef6b569f53ed3af6d4185cdac52a173")


