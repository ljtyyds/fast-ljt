
(cl:in-package :asdf)

(defsystem "mapmsgs-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :nav_msgs-msg
               :sensor_msgs-msg
               :std_msgs-msg
)
  :components ((:file "_package")
    (:file "mapodom" :depends-on ("_package_mapodom"))
    (:file "_package_mapodom" :depends-on ("_package"))
  ))