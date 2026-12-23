;; Auto-generated. Do not edit!


(when (boundp 'gcopter::traj)
  (if (not (find-package "GCOPTER"))
    (make-package "GCOPTER"))
  (shadow 'traj (find-package "GCOPTER")))
(unless (find-package "GCOPTER::TRAJ")
  (make-package "GCOPTER::TRAJ"))

(in-package "ROS")
;;//! \htmlinclude traj.msg.html
(if (not (find-package "STD_MSGS"))
  (ros::roseus-add-msgs "std_msgs"))


(defclass gcopter::traj
  :super ros::object
  :slots (_header _traj_start_time _innerpoints _t_pts _init_p _init_v _init_a _tail_p _tail_v _tail_a ))

(defmethod gcopter::traj
  (:init
   (&key
    ((:header __header) (instance std_msgs::Header :init))
    ((:traj_start_time __traj_start_time) (instance ros::time :init))
    ((:innerpoints __innerpoints) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:t_pts __t_pts) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:init_p __init_p) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:init_v __init_v) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:init_a __init_a) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:tail_p __tail_p) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:tail_v __tail_v) (make-array 0 :initial-element 0.0 :element-type :float))
    ((:tail_a __tail_a) (make-array 0 :initial-element 0.0 :element-type :float))
    )
   (send-super :init)
   (setq _header __header)
   (setq _traj_start_time __traj_start_time)
   (setq _innerpoints __innerpoints)
   (setq _t_pts __t_pts)
   (setq _init_p __init_p)
   (setq _init_v __init_v)
   (setq _init_a __init_a)
   (setq _tail_p __tail_p)
   (setq _tail_v __tail_v)
   (setq _tail_a __tail_a)
   self)
  (:header
   (&rest __header)
   (if (keywordp (car __header))
       (send* _header __header)
     (progn
       (if __header (setq _header (car __header)))
       _header)))
  (:traj_start_time
   (&optional __traj_start_time)
   (if __traj_start_time (setq _traj_start_time __traj_start_time)) _traj_start_time)
  (:innerpoints
   (&optional __innerpoints)
   (if __innerpoints (setq _innerpoints __innerpoints)) _innerpoints)
  (:t_pts
   (&optional __t_pts)
   (if __t_pts (setq _t_pts __t_pts)) _t_pts)
  (:init_p
   (&optional __init_p)
   (if __init_p (setq _init_p __init_p)) _init_p)
  (:init_v
   (&optional __init_v)
   (if __init_v (setq _init_v __init_v)) _init_v)
  (:init_a
   (&optional __init_a)
   (if __init_a (setq _init_a __init_a)) _init_a)
  (:tail_p
   (&optional __tail_p)
   (if __tail_p (setq _tail_p __tail_p)) _tail_p)
  (:tail_v
   (&optional __tail_v)
   (if __tail_v (setq _tail_v __tail_v)) _tail_v)
  (:tail_a
   (&optional __tail_a)
   (if __tail_a (setq _tail_a __tail_a)) _tail_a)
  (:serialization-length
   ()
   (+
    ;; std_msgs/Header _header
    (send _header :serialization-length)
    ;; time _traj_start_time
    8
    ;; float64[] _innerpoints
    (* 8    (length _innerpoints)) 4
    ;; float64[] _t_pts
    (* 8    (length _t_pts)) 4
    ;; float64[] _init_p
    (* 8    (length _init_p)) 4
    ;; float64[] _init_v
    (* 8    (length _init_v)) 4
    ;; float64[] _init_a
    (* 8    (length _init_a)) 4
    ;; float64[] _tail_p
    (* 8    (length _tail_p)) 4
    ;; float64[] _tail_v
    (* 8    (length _tail_v)) 4
    ;; float64[] _tail_a
    (* 8    (length _tail_a)) 4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; std_msgs/Header _header
       (send _header :serialize s)
     ;; time _traj_start_time
       (write-long (send _traj_start_time :sec) s) (write-long (send _traj_start_time :nsec) s)
     ;; float64[] _innerpoints
     (write-long (length _innerpoints) s)
     (dotimes (i (length _innerpoints))
       (sys::poke (elt _innerpoints i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[] _t_pts
     (write-long (length _t_pts) s)
     (dotimes (i (length _t_pts))
       (sys::poke (elt _t_pts i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[] _init_p
     (write-long (length _init_p) s)
     (dotimes (i (length _init_p))
       (sys::poke (elt _init_p i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[] _init_v
     (write-long (length _init_v) s)
     (dotimes (i (length _init_v))
       (sys::poke (elt _init_v i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[] _init_a
     (write-long (length _init_a) s)
     (dotimes (i (length _init_a))
       (sys::poke (elt _init_a i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[] _tail_p
     (write-long (length _tail_p) s)
     (dotimes (i (length _tail_p))
       (sys::poke (elt _tail_p i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[] _tail_v
     (write-long (length _tail_v) s)
     (dotimes (i (length _tail_v))
       (sys::poke (elt _tail_v i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;; float64[] _tail_a
     (write-long (length _tail_a) s)
     (dotimes (i (length _tail_a))
       (sys::poke (elt _tail_a i) (send s :buffer) (send s :count) :double) (incf (stream-count s) 8)
       )
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; std_msgs/Header _header
     (send _header :deserialize buf ptr-) (incf ptr- (send _header :serialization-length))
   ;; time _traj_start_time
     (send _traj_start_time :sec (sys::peek buf ptr- :integer)) (incf ptr- 4)  (send _traj_start_time :nsec (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; float64[] _innerpoints
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _innerpoints (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _innerpoints i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64[] _t_pts
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _t_pts (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _t_pts i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64[] _init_p
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _init_p (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _init_p i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64[] _init_v
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _init_v (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _init_v i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64[] _init_a
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _init_a (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _init_a i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64[] _tail_p
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _tail_p (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _tail_p i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64[] _tail_v
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _tail_v (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _tail_v i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;; float64[] _tail_a
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _tail_a (instantiate float-vector n))
     (dotimes (i n)
     (setf (elt _tail_a i) (sys::peek buf ptr- :double)) (incf ptr- 8)
     ))
   ;;
   self)
  )

(setf (get gcopter::traj :md5sum-) "721d347f0d8b23c92d029e3afdc0e888")
(setf (get gcopter::traj :datatype-) "gcopter/traj")
(setf (get gcopter::traj :definition-)
      "std_msgs/Header header

time traj_start_time

float64[] innerpoints
float64[] t_pts

float64[] init_p
float64[] init_v
float64[] init_a
float64[] tail_p
float64[] tail_v
float64[] tail_a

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



(provide :gcopter/traj "721d347f0d8b23c92d029e3afdc0e888")


