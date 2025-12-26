
(cl:in-package :asdf)

(defsystem "xsens_mtw_driver-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils )
  :components ((:file "_package")
    (:file "xsens2kinova" :depends-on ("_package_xsens2kinova"))
    (:file "_package_xsens2kinova" :depends-on ("_package"))
  ))