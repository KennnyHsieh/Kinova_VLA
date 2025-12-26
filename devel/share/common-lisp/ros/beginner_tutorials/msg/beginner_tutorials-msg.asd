
(cl:in-package :asdf)

(defsystem "beginner_tutorials-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils )
  :components ((:file "_package")
    (:file "kinovaMsg" :depends-on ("_package_kinovaMsg"))
    (:file "_package_kinovaMsg" :depends-on ("_package"))
  ))