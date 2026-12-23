
(cl:in-package :asdf)

(defsystem "gcopter-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :std_msgs-msg
)
  :components ((:file "_package")
    (:file "fake_state" :depends-on ("_package_fake_state"))
    (:file "_package_fake_state" :depends-on ("_package"))
    (:file "traj" :depends-on ("_package_traj"))
    (:file "_package_traj" :depends-on ("_package"))
    (:file "traj_pva_yaw" :depends-on ("_package_traj_pva_yaw"))
    (:file "_package_traj_pva_yaw" :depends-on ("_package"))
  ))