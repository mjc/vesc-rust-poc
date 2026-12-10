(import "src/package_lib.bin" 'package-lib)
(load-native-lib package-lib)

(define fw-ver (sysinfo 'fw-ver))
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

(if (or (>= (first fw-ver) 7) (and (= (first fw-ver) 6) (>= (second fw-ver) 5)))
    (progn
        (trap (set-batt-soc-mode 2))
        (if (sync-regen-cut)
            (spawn "FOB regen cut" 50 regen-cut-loop)
        )
    )
)

; Start the BMS polling loop in a thread if enabled
(if (ext-bms)
    (if (or (>= (first fw-ver) 7) (and (= (first fw-ver) 6) (>= (second fw-ver) 5)))
        (progn
            (import "bms.lisp" 'bms)
            (read-eval-program bms)
            (spawn "Float Out Boy BMS" 50 bms-loop)
        )
        (print "[float-out-boy] BMS Integration: Unsupported firmware version, 6.05+ required.")
    )
)
