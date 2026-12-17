(import "src/package_lib.bin" 'package-lib)
(load-native-lib package-lib)

(define fw-ver (sysinfo 'fw-ver))
(apply ext-set-fw-version fw-ver)
(if (or (>= (first fw-ver) 7) (and (= (first fw-ver) 6) (>= (second fw-ver) 5))) (trap (set-batt-soc-mode 2)))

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
