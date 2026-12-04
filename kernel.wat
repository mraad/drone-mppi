;; MPPI rollout + cost kernel. Mirrors rolloutJS in mppi.js op-for-op so costs match bit-for-bit.
;; Memory layout (byte offsets, all f64):
;;   0      : trees, 3 per tree: cx, cy, rr  (rr = (treeR + droneR)^2)
;;   $ctrl  : controls, K*T*2: ax, ay per step
;;   $costs : K output costs
(module
  (memory (export "mem") 1)
  (func (export "rollout")
    (param $K i32) (param $T i32) (param $nTr i32) (param $ctrl i32) (param $costs i32)
    (param $x0 f64) (param $y0 f64) (param $vx0 f64) (param $vy0 f64)
    (param $gx f64) (param $gy f64) (param $dt f64) (param $W f64) (param $H f64) (param $hit f64)
    (local $k i32) (local $t i32) (local $i i32) (local $p i32) (local $tp i32)
    (local $x f64) (local $y f64) (local $vx f64) (local $vy f64)
    (local $c f64) (local $dx f64) (local $dy f64)
    (local.set $p (local.get $ctrl))
    (block $kend (loop $kl
      (br_if $kend (i32.ge_u (local.get $k) (local.get $K)))
      (local.set $x (local.get $x0)) (local.set $y (local.get $y0))
      (local.set $vx (local.get $vx0)) (local.set $vy (local.get $vy0))
      (local.set $c (f64.const 0))
      (local.set $t (i32.const 0))
      (block $tend (loop $tl
        (br_if $tend (i32.ge_u (local.get $t) (local.get $T)))
        ;; integrate: v += a*dt; p += v*dt
        (local.set $vx (f64.add (local.get $vx) (f64.mul (f64.load (local.get $p)) (local.get $dt))))
        (local.set $vy (f64.add (local.get $vy) (f64.mul (f64.load offset=8 (local.get $p)) (local.get $dt))))
        (local.set $x (f64.add (local.get $x) (f64.mul (local.get $vx) (local.get $dt))))
        (local.set $y (f64.add (local.get $y) (f64.mul (local.get $vy) (local.get $dt))))
        ;; distance-to-goal cost
        (local.set $dx (f64.sub (local.get $x) (local.get $gx)))
        (local.set $dy (f64.sub (local.get $y) (local.get $gy)))
        (local.set $c (f64.add (local.get $c)
          (f64.sqrt (f64.add (f64.mul (local.get $dx) (local.get $dx)) (f64.mul (local.get $dy) (local.get $dy))))))
        ;; tree collisions
        (local.set $i (i32.const 0)) (local.set $tp (i32.const 0))
        (block $iend (loop $il
          (br_if $iend (i32.ge_u (local.get $i) (local.get $nTr)))
          (local.set $dx (f64.sub (local.get $x) (f64.load (local.get $tp))))
          (local.set $dy (f64.sub (local.get $y) (f64.load offset=8 (local.get $tp))))
          (if (f64.lt (f64.add (f64.mul (local.get $dx) (local.get $dx)) (f64.mul (local.get $dy) (local.get $dy)))
                      (f64.load offset=16 (local.get $tp)))
            (then (local.set $c (f64.add (local.get $c) (local.get $hit)))))
          (local.set $i (i32.add (local.get $i) (i32.const 1)))
          (local.set $tp (i32.add (local.get $tp) (i32.const 24)))
          (br $il)))
        ;; leaving the map counts as a collision
        (if (i32.or (i32.or (f64.lt (local.get $x) (f64.const 0)) (f64.gt (local.get $x) (local.get $W)))
                    (i32.or (f64.lt (local.get $y) (f64.const 0)) (f64.gt (local.get $y) (local.get $H))))
          (then (local.set $c (f64.add (local.get $c) (local.get $hit)))))
        (local.set $p (i32.add (local.get $p) (i32.const 16)))
        (local.set $t (i32.add (local.get $t) (i32.const 1)))
        (br $tl)))
      (f64.store (i32.add (local.get $costs) (i32.shl (local.get $k) (i32.const 3))) (local.get $c))
      (local.set $k (i32.add (local.get $k) (i32.const 1)))
      (br $kl)))))
