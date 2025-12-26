;; Auto-generated. Do not edit!


(when (boundp 'xsens_mtw_driver::xsens2kinova)
  (if (not (find-package "XSENS_MTW_DRIVER"))
    (make-package "XSENS_MTW_DRIVER"))
  (shadow 'xsens2kinova (find-package "XSENS_MTW_DRIVER")))
(unless (find-package "XSENS_MTW_DRIVER::XSENS2KINOVA")
  (make-package "XSENS_MTW_DRIVER::XSENS2KINOVA"))

(in-package "ROS")
;;//! \htmlinclude xsens2kinova.msg.html


(defclass xsens_mtw_driver::xsens2kinova
  :super ros::object
  :slots (_position _attitude _velocity_pos _velocity_att ))

(defmethod xsens_mtw_driver::xsens2kinova
  (:init
   (&key
    ((:position __position) (make-array 3 :initial-element 0.0 :element-type :float))
    ((:attitude __attitude) (make-array 3 :initial-element 0.0 :element-type :float))
    ((:velocity_pos __velocity_pos) (make-array 3 :initial-element 0.0 :element-type :float))
    ((:velocity_att __velocity_att) (make-array 3 :initial-element 0.0 :element-type :float))
    )
   (send-super :init)
   (setq _position __position)
   (setq _attitude __attitude)
   (setq _velocity_pos __velocity_pos)
   (setq _velocity_att __velocity_att)
   self)
  (:position
   (&optional __position)
   (if __position (setq _position __position)) _position)
  (:attitude
   (&optional __attitude)
   (if __attitude (setq _attitude __attitude)) _attitude)
  (:velocity_pos
   (&optional __velocity_pos)
   (if __velocity_pos (setq _velocity_pos __velocity_pos)) _velocity_pos)
  (:velocity_att
   (&optional __velocity_att)
   (if __velocity_att (setq _velocity_att __velocity_att)) _velocity_att)
  (:serialization-length
   ()
   (+
    ;; float64[3] _position
    (* 8    3)
    ;; float64[3] _attitude
    (* 8    3)
    ;; float64[3] _velocity_pos
    (* 8    3)
    ;; float64[3] _velocity_att
    (* 8    3)
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float64[3] _position
     (dotimes (i 3)
       (sys::poke (elt _position i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[3] _attitude
     (dotimes (i 3)
       (sys::poke (elt _attitude i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[3] _velocity_pos
     (dotimes (i 3)
       (sys::poke (elt _velocity_pos i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[3] _velocity_att
     (dotimes (i 3)
       (sys::poke (elt _velocity_att i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float64[3] _position
   (dotimes (i (length _position))
     (setf (elt _position i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     )
   ;; float64[3] _attitude
   (dotimes (i (length _attitude))
     (setf (elt _attitude i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     )
   ;; float64[3] _velocity_pos
   (dotimes (i (length _velocity_pos))
     (setf (elt _velocity_pos i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     )
   ;; float64[3] _velocity_att
   (dotimes (i (length _velocity_att))
     (setf (elt _velocity_att i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     )
   ;;
   self)
  )

(setf (get xsens_mtw_driver::xsens2kinova :md5sum-) "d528795cb9e5d6ca194ab33995c35df5")
(setf (get xsens_mtw_driver::xsens2kinova :datatype-) "xsens_mtw_driver/xsens2kinova")
(setf (get xsens_mtw_driver::xsens2kinova :definition-)
      "float64[3] position
float64[3] attitude
float64[3] velocity_pos
float64[3] velocity_att
")



(provide :xsens_mtw_driver/xsens2kinova "d528795cb9e5d6ca194ab33995c35df5")


