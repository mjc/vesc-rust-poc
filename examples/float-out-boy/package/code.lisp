(import "src/package_lib.bin" 'package-lib)
(load-native-lib package-lib)

(define fw-ver (sysinfo 'fw-ver))
(define fw-605 (or (>= (first fw-ver) 7) (and (= (first fw-ver) 6) (>= (second fw-ver) 5))))
(defun sync-regen-cut () {
    (var rc-start (trap (conf-get 'l-battery-regen-cut-start)))
    (var rc-end (trap (conf-get 'l-battery-regen-cut-end)))
    (if (and (eq (first rc-start) 'exit-ok) (eq (first rc-end) 'exit-ok))
        (progn
            (ext-set-regen-cut (second rc-start) (second rc-end))
            t
        )
        (progn
            (ext-set-regen-cut 0 0)
            nil
        )
    )
})

(defun regen-cut-loop () {
    (loopwhile t {
        (sleep 1.0)
        (sync-regen-cut)
    })
})

(if fw-605
    (progn
        (trap (set-batt-soc-mode 2))
        (if (sync-regen-cut)
            (spawn "FOB-RC" 50 regen-cut-loop)
        )
    )
)

; Start the BMS polling loop in a thread if enabled
(if (ext-bms)
    (if fw-605
        (progn
            (import "bms.lisp" 'bms)
            (read-eval-program bms)
            (spawn "FOB BMS" 50 bms-loop)
        )
        (print "[FOB] BMS needs 6.05+")
    )
)
