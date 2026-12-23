;; Auto-generated. Do not edit!


(when (boundp 'gcopter::fake_state)
  (if (not (find-package "GCOPTER"))
    (make-package "GCOPTER"))
  (shadow 'fake_state (find-package "GCOPTER")))
(unless (find-package "GCOPTER::FAKE_STATE")
  (make-package "GCOPTER::FAKE_STATE"))

(in-package "ROS")
;;//! \htmlinclude fake_state.msg.html
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass gcopter::fake_state
  :super ros::object
  :slots (_header _posY _velY _accY _thr _quat _omg ))

(defmethod gcopter::fake_state
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:posY __posY) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:velY __velY) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:accY __accY) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:thr __thr) 0.0)
    ((:quat __quat) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:omg __omg) (make-array 0 :initial-element 0.0 :element-type :float))
    )
   (send-super :init)
   (setq _header __header)
   (setq _posY __posY)
   (setq _velY __velY)
   (setq _accY __accY)
   (setq _thr (float __thr))
   (setq _quat __quat)
   (setq _omg __omg)
   self)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:posY
   (&optional __posY)
   (if __posY (setq _posY __posY)) _posY)
  (:velY
   (&optional __velY)
   (if __velY (setq _velY __velY)) _velY)
  (:accY
   (&optional __accY)
   (if __accY (setq _accY __accY)) _accY)
  (:thr
   (&optional __thr)
   (if __thr (setq _thr __thr)) _thr)
  (:quat
   (&optional __quat)
   (if __quat (setq _quat __quat)) _quat)
  (:omg
   (&optional __omg)
   (if __omg (setq _omg __omg)) _omg)
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; float64[] _posY
    (* 8    (length _posY)) 4
    ;; float64[] _velY
    (* 8    (length _velY)) 4
    ;; float64[] _accY
    (* 8    (length _accY)) 4
    ;; float64 _thr
    8
    ;; float64[] _quat
    (* 8    (length _quat)) 4
    ;; float64[] _omg
    (* 8    (length _omg)) 4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; float64[] _posY
     (write-long (length _posY) s)
     (dotimes (i (length _posY))
       (sys::poke (elt _posY i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[] _velY
     (write-long (length _velY) s)
     (dotimes (i (length _velY))
       (sys::poke (elt _velY i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[] _accY
     (write-long (length _accY) s)
     (dotimes (i (length _accY))
       (sys::poke (elt _accY i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64 _thr
       (sys::poke _thr (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
     ;; float64[] _quat
     (write-long (length _quat) s)
     (dotimes (i (length _quat))
       (sys::poke (elt _quat i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[] _omg
     (write-long (length _omg) s)
     (dotimes (i (length _omg))
       (sys::poke (elt _omg i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; float64[] _posY
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _posY (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _posY i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64[] _velY
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _velY (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _velY i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64[] _accY
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _accY (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _accY i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64 _thr
     (setq _thr (sys::peek buf ptr- :double)) (incf ptr- 8)
   ;; float64[] _quat
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _quat (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _quat i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64[] _omg
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _omg (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _omg i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;;
   self)
  )

(setf (get gcopter::fake_state :md5sum-) "69bfb45b153cee5fae27401abcf21bb3")
(setf (get gcopter::fake_state :datatype-) "gcopter/fake_state")
(setf (get gcopter::fake_state :definition-)
      "std_msgs/Header header

float64[] posY
float64[] velY
float64[] accY

float64 thr
float64[] quat
float64[] omg

================================================================================
MSG: std_msgs/Header
# Standard metadata for higher-level stamped data types.
# This is generally used to communicate timestamped data 
# in a particular coordinate frame.
# 
# sequence ID: consecutively increasing ID 
uint32 seq
#Two-integer timestamp that is expressed as:
# * stamp.sec: seconds (stamp_secs) since epoch (in Python the variable is called 'secs')
# * stamp.nsec: nanoseconds since stamp_secs (in Python the variable is called 'nsecs')
# time-handling sugar is provided by the client library
time stamp
#Frame this data is associated with
string frame_id

")



(provide :gcopter/fake_state "69bfb45b153cee5fae27401abcf21bb3")


