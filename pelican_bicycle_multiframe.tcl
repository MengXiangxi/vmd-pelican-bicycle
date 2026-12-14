# ==============================================================================
# VMD Tcl Script: Multi-Frame 3D Pelican Riding a Bicycle (多帧轨迹几何动画版)
# ==============================================================================
# 说明：
#   本脚本为一个独立完整的 VMD Tcl 文件，仅使用 VMD 原生 3D 几何图元 (graphics)，
#   不加载任何分子或原子。
#   脚本创建一个包含 24 帧 (numframes = 24) 的多帧 Molecule，并通过绑定 VMD 内置
#   帧状态变量 ::vmd_frame($gid) 的写入追踪 (trace)，将每一帧的 3D 几何姿态预编译缓存
#   到对应的轨迹帧上。
#
# 使用方式：
#   1. 在 VMD Tk Console 中执行:
#        source pelican_bicycle_multiframe.tcl
#      或命令行直接启动:
#        vmd -e pelican_bicycle_multiframe.tcl
#   2. 加载后，VMD Main 主窗口的时间轴滑块即拥有 24 个动画帧 (Frame 0 ~ 23)：
#      - 可直接拖动 VMD Main 窗口底部的帧滑块逐帧查看；
#      - 可直接点击 VMD Main 窗口右下角的播放键 (Play) 循环播放蹬车动画；
#      - 可使用 VMD Movie Maker 插件 (Trajectory 模式) 直接导出动画视频/GIF；
#      - 也可在控制台调用 `animate goto <帧号>` 或 `::PelicanBike::play 3`。
# ==============================================================================

namespace eval ::PelicanBike {
    variable pi 3.14159265358979323846
    variable gid -1
    variable num_frames 24
    variable recording 0
    variable cmd_buffer {}
    variable static_count 0
    variable frame_cmds
    array set frame_cmds {}
    variable view_initialized 0
}

# ------------------------------------------------------------------------------
# 1. 图形指令录制器 (将每帧几何图元预编译为平坦指令块，实现毫秒级切帧)
# ------------------------------------------------------------------------------
proc ::PelicanBike::g {gid args} {
    variable recording
    variable cmd_buffer
    if {$recording} {
        lappend cmd_buffer [linsert $args 0 graphics $gid]
    } else {
        graphics $gid {*}$args
    }
}

proc ::PelicanBike::begin_record {} {
    variable recording
    variable cmd_buffer
    set recording 1
    set cmd_buffer {}
}

proc ::PelicanBike::end_record {} {
    variable recording
    variable cmd_buffer
    set recording 0
    set script [join $cmd_buffer "\n"]
    set cmd_buffer {}
    return $script
}

# ------------------------------------------------------------------------------
# 2. 基础三维向量运算与双骨逆运动学 (2-Bone IK)
# ------------------------------------------------------------------------------
proc ::PelicanBike::vadd {a b} {
    lassign $a ax ay az
    lassign $b bx by bz
    return [list [expr {$ax + $bx}] [expr {$ay + $by}] [expr {$az + $bz}]]
}

proc ::PelicanBike::vsub {a b} {
    lassign $a ax ay az
    lassign $b bx by bz
    return [list [expr {$ax - $bx}] [expr {$ay - $by}] [expr {$az - $bz}]]
}

proc ::PelicanBike::vscale {a s} {
    lassign $a ax ay az
    return [list [expr {$ax * $s}] [expr {$ay * $s}] [expr {$az * $s}]]
}

proc ::PelicanBike::vdot {a b} {
    lassign $a ax ay az
    lassign $b bx by bz
    return [expr {$ax * $bx + $ay * $by + $az * $bz}]
}

proc ::PelicanBike::vcross {a b} {
    lassign $a ax ay az
    lassign $b bx by bz
    return [list \
        [expr {$ay * $bz - $az * $by}] \
        [expr {$az * $bx - $ax * $bz}] \
        [expr {$ax * $by - $ay * $bx}]]
}

proc ::PelicanBike::vlen {a} {
    lassign $a ax ay az
    return [expr {sqrt($ax * $ax + $ay * $ay + $az * $az)}]
}

proc ::PelicanBike::vnorm {a} {
    set len [vlen $a]
    if {$len < 1.0e-12} {
        return {0.0 1.0 0.0}
    }
    return [vscale $a [expr {1.0 / $len}]]
}

proc ::PelicanBike::bezier3_pt {p0 p1 p2 p3 t} {
    set u [expr {1.0 - $t}]
    set b0 [expr {$u * $u * $u}]
    set b1 [expr {3.0 * $u * $u * $t}]
    set b2 [expr {3.0 * $u * $t * $t}]
    set b3 [expr {$t * $t * $t}]
    lassign $p0 x0 y0 z0
    lassign $p1 x1 y1 z1
    lassign $p2 x2 y2 z2
    lassign $p3 x3 y3 z3
    return [list \
        [expr {$b0*$x0 + $b1*$x1 + $b2*$x2 + $b3*$x3}] \
        [expr {$b0*$y0 + $b1*$y1 + $b2*$y2 + $b3*$y3}] \
        [expr {$b0*$z0 + $b1*$z1 + $b2*$z2 + $b3*$z3}]]
}

proc ::PelicanBike::bezier3_tan {p0 p1 p2 p3 t} {
    set u [expr {1.0 - $t}]
    set d0 [expr {3.0 * $u * $u}]
    set d1 [expr {6.0 * $u * $t}]
    set d2 [expr {3.0 * $t * $t}]
    set v0 [vsub $p1 $p0]
    set v1 [vsub $p2 $p1]
    set v2 [vsub $p3 $p2]
    return [vnorm [vadd [vadd [vscale $v0 $d0] [vscale $v1 $d1]] [vscale $v2 $d2]]]
}

proc ::PelicanBike::ortho_frame {tan {up_hint {0.0 1.0 0.0}}} {
    set t [vnorm $tan]
    if {abs([vdot $t $up_hint]) > 0.92} {
        set up_hint {1.0 0.0 0.0}
    }
    set b [vnorm [vcross $t $up_hint]]
    set n [vnorm [vcross $b $t]]
    return [list $n $b]
}

# 平面双骨逆运动学求解器 (2-Bone IK in XY Plane)
proc ::PelicanBike::solve_leg_ik {hip ankle L1 L2 {z_knee 0.74}} {
    lassign $hip hx hy hz
    lassign $ankle ax ay az
    set dx [expr {$ax - $hx}]
    set dy [expr {$ay - $hy}]
    set D  [expr {sqrt($dx * $dx + $dy * $dy)}]
    set max_reach [expr {$L1 + $L2 - 1.0e-3}]
    if {$D > $max_reach} {
        set D $max_reach
    }
    if {$D < 1.0e-4} {
        set D 1.0e-4
    }
    set a [expr {($L1 * $L1 - $L2 * $L2 + $D * $D) / (2.0 * $D)}]
    set h_sq [expr {$L1 * $L1 - $a * $a}]
    set h [expr {$h_sq > 0.0 ? sqrt($h_sq) : 0.0}]

    set ux [expr {$dx / $D}]
    set uy [expr {$dy / $D}]
    set nx [expr {-$uy}]
    set ny $ux

    set kx [expr {$hx + $a * $ux + $h * $nx}]
    set ky [expr {$hy + $a * $uy + $h * $ny}]
    return [list $kx $ky $z_knee]
}

# ------------------------------------------------------------------------------
# 3. 高阶纯几何图元生成器 (基于 sphere / cylinder / trinorm)
# ------------------------------------------------------------------------------
proc ::PelicanBike::draw_capsule {gid p1 p2 r {res 18}} {
    if {[vlen [vsub $p2 $p1]] > 1.0e-5} {
        g $gid cylinder $p1 $p2 radius $r resolution $res filled yes
    }
    g $gid sphere $p1 radius $r resolution $res
    g $gid sphere $p2 radius $r resolution $res
}

proc ::PelicanBike::draw_frustum {gid p1 p2 r1 r2 {res 12} {caps 1}} {
    variable pi
    set axis [vsub $p2 $p1]
    set len [vlen $axis]
    if {$len < 1.0e-5} {
        g $gid sphere $p1 radius $r1 resolution $res
        return
    }
    lassign [ortho_frame $axis] n b
    for {set i 0} {$i < $res} {incr i} {
        set a0 [expr {2.0 * $pi * $i / double($res)}]
        set a1 [expr {2.0 * $pi * ($i + 1) / double($res)}]

        set dir0 [vadd [vscale $n [expr {cos($a0)}]] [vscale $b [expr {sin($a0)}]]]
        set dir1 [vadd [vscale $n [expr {cos($a1)}]] [vscale $b [expr {sin($a1)}]]]

        set p10 [vadd $p1 [vscale $dir0 $r1]]
        set p11 [vadd $p1 [vscale $dir1 $r1]]
        set p20 [vadd $p2 [vscale $dir0 $r2]]
        set p21 [vadd $p2 [vscale $dir1 $r2]]

        g $gid trinorm $p10 $p21 $p20 $dir0 $dir1 $dir0
        g $gid trinorm $p10 $p11 $p21 $dir0 $dir1 $dir1
    }
    if {$caps} {
        if {$r1 > 1.0e-4} { g $gid sphere $p1 radius $r1 resolution $res }
        if {$r2 > 1.0e-4} { g $gid sphere $p2 radius $r2 resolution $res }
    }
}

proc ::PelicanBike::draw_bezier_tube {gid p0 p1 p2 p3 rx0 rz0 rx1 rz1 {steps 11} {res 12} {caps 1}} {
    variable pi
    set rings {}
    set norms {}
    set prev_t [bezier3_tan $p0 $p1 $p2 $p3 0.0]
    lassign [ortho_frame $prev_t {0.0 0.0 1.0}] n_vec b_vec

    for {set k 0} {$k <= $steps} {incr k} {
        set t [expr {double($k) / double($steps)}]
        set c [bezier3_pt $p0 $p1 $p2 $p3 $t]
        set cur_t [bezier3_tan $p0 $p1 $p2 $p3 $t]
        if {$k > 0} {
            set b_vec [vnorm [vcross $cur_t $n_vec]]
            set n_vec [vnorm [vcross $b_vec $cur_t]]
        }
        set s [expr {0.5 - 0.5 * cos($pi * $t)}]
        set rx [expr {(1.0 - $s) * $rx0 + $s * $rx1}]
        set rz [expr {(1.0 - $s) * $rz0 + $s * $rz1}]

        set ring_pts {}
        set ring_nrms {}
        for {set i 0} {$i <= $res} {incr i} {
            set a [expr {2.0 * $pi * $i / double($res)}]
            set ca [expr {cos($a)}]
            set sa [expr {sin($a)}]
            set offset [vadd [vscale $n_vec [expr {$rx * $ca}]] [vscale $b_vec [expr {$rz * $sa}]]]
            set nrm [vnorm [vadd [vscale $n_vec [expr {$ca / ($rx + 1.0e-6)}]] [vscale $b_vec [expr {$sa / ($rz + 1.0e-6)}]]]]
            lappend ring_pts [vadd $c $offset]
            lappend ring_nrms $nrm
        }
        lappend rings $ring_pts
        lappend norms $ring_nrms
    }

    for {set k 0} {$k < $steps} {incr k} {
        set rA [lindex $rings $k]
        set rB [lindex $rings [expr {$k + 1}]]
        set nA [lindex $norms $k]
        set nB [lindex $norms [expr {$k + 1}]]
        for {set i 0} {$i < $res} {incr i} {
            set i1 [expr {$i + 1}]
            set p00 [lindex $rA $i]
            set p01 [lindex $rA $i1]
            set p10 [lindex $rB $i]
            set p11 [lindex $rB $i1]
            set n00 [lindex $nA $i]
            set n01 [lindex $nA $i1]
            set n10 [lindex $nB $i]
            set n11 [lindex $nB $i1]
            g $gid trinorm $p00 $p11 $p10 $n00 $n11 $n10
            g $gid trinorm $p00 $p01 $p11 $n00 $n01 $n11
        }
    }
    if {$caps} {
        set r0 [expr {0.5 * ($rx0 + $rz0)}]
        set r1 [expr {0.5 * ($rx1 + $rz1)}]
        if {$r0 > 1.0e-4} { g $gid sphere $p0 radius $r0 resolution $res }
        if {$r1 > 1.0e-4} { g $gid sphere $p3 radius $r1 resolution $res }
    }
}

proc ::PelicanBike::draw_torus_xy {gid center R r {u_steps 28} {v_steps 12}} {
    variable pi
    lassign $center cx cy cz
    set pts {}
    set nrms {}
    for {set i 0} {$i <= $u_steps} {incr i} {
        set u [expr {2.0 * $pi * $i / double($u_steps)}]
        set cu [expr {cos($u)}]
        set su [expr {sin($u)}]
        set row_p {}
        set row_n {}
        for {set j 0} {$j <= $v_steps} {incr j} {
            set v [expr {2.0 * $pi * $j / double($v_steps)}]
            set cv [expr {cos($v)}]
            set sv [expr {sin($v)}]
            set rad [expr {$R + $r * $cv}]
            set px [expr {$cx + $rad * $cu}]
            set py [expr {$cy + $rad * $su}]
            set pz [expr {$cz + $r * $sv}]
            set nx [expr {$cv * $cu}]
            set ny [expr {$cv * $su}]
            set nz $sv
            lappend row_p [list $px $py $pz]
            lappend row_n [list $nx $ny $nz]
        }
        lappend pts $row_p
        lappend nrms $row_n
    }
    for {set i 0} {$i < $u_steps} {incr i} {
        set i1 [expr {$i + 1}]
        set pA [lindex $pts $i]
        set pB [lindex $pts $i1]
        set nA [lindex $nrms $i]
        set nB [lindex $nrms $i1]
        for {set j 0} {$j < $v_steps} {incr j} {
            set j1 [expr {$j + 1}]
            g $gid trinorm \
                [lindex $pA $j] [lindex $pB $j] [lindex $pB $j1] \
                [lindex $nA $j] [lindex $nB $j] [lindex $nB $j1]
            g $gid trinorm \
                [lindex $pA $j] [lindex $pB $j1] [lindex $pA $j1] \
                [lindex $nA $j] [lindex $nB $j1] [lindex $nA $j1]
        }
    }
}

proc ::PelicanBike::draw_ellipsoid {gid center radii axis_u axis_v axis_w {u_steps 18} {v_steps 12}} {
    variable pi
    lassign $radii ru rv rw
    set u_hat [vnorm $axis_u]
    set v_hat [vnorm $axis_v]
    set w_hat [vnorm $axis_w]
    if {[vdot [vcross $u_hat $v_hat] $w_hat] < 0.0} {
        set w_hat [vscale $w_hat -1.0]
    }

    set pts {}
    set nrms {}
    for {set i 0} {$i <= $v_steps} {incr i} {
        set theta [expr {$pi * $i / double($v_steps)}]
        set st [expr {sin($theta)}]
        set ct [expr {cos($theta)}]
        set row_p {}
        set row_n {}
        for {set j 0} {$j <= $u_steps} {incr j} {
            set phi [expr {2.0 * $pi * $j / double($u_steps)}]
            set cp [expr {cos($phi)}]
            set sp [expr {sin($phi)}]

            set lu [expr {$st * $cp}]
            set lv [expr {$ct}]
            set lw [expr {$st * $sp}]

            set pos $center
            set pos [vadd $pos [vscale $u_hat [expr {$ru * $lu}]]]
            set pos [vadd $pos [vscale $v_hat [expr {$rv * $lv}]]]
            set pos [vadd $pos [vscale $w_hat [expr {$rw * $lw}]]]

            set nvec [vadd \
                [vadd [vscale $u_hat [expr {$lu / ($ru + 1.0e-6)}]] \
                      [vscale $v_hat [expr {$lv / ($rv + 1.0e-6)}]]] \
                [vscale $w_hat [expr {$lw / ($rw + 1.0e-6)}]]]
            set nvec [vnorm $nvec]

            lappend row_p $pos
            lappend row_n $nvec
        }
        lappend pts $row_p
        lappend nrms $row_n
    }

    for {set i 0} {$i < $v_steps} {incr i} {
        set i1 [expr {$i + 1}]
        set pA [lindex $pts $i]
        set pB [lindex $pts $i1]
        set nA [lindex $nrms $i]
        set nB [lindex $nrms $i1]
        for {set j 0} {$j < $u_steps} {incr j} {
            set j1 [expr {$j + 1}]
            g $gid trinorm \
                [lindex $pA $j] [lindex $pB $j1] [lindex $pB $j] \
                [lindex $nA $j] [lindex $nB $j1] [lindex $nB $j]
            g $gid trinorm \
                [lindex $pA $j] [lindex $pA $j1] [lindex $pB $j1] \
                [lindex $nA $j] [lindex $nA $j1] [lindex $nB $j1]
        }
    }
}

# ------------------------------------------------------------------------------
# 4. 配色与材质初始化
# ------------------------------------------------------------------------------
proc ::PelicanBike::init_palette {} {
    color Display Background iceblue
    color change rgb iceblue 0.14 0.19 0.27

    color change rgb white   0.97 0.96 0.93 ;# 鹈鹕白羽
    color change rgb silver  0.80 0.84 0.89 ;# 金属轮圈/辐条/前叉/车把
    color change rgb gray    0.45 0.48 0.54 ;# 灰褐色覆羽/链条/路面线条
    color change rgb black   0.13 0.14 0.17 ;# 橡胶轮胎/初级飞羽尖端/瞳孔
    color change rgb cyan    0.08 0.68 0.80 ;# 自行车蓝绿色车架
    color change rgb yellow  0.98 0.79 0.16 ;# 鹈鹕上喙/车铃/眼环
    color change rgb orange  0.96 0.47 0.12 ;# 鹈鹕标志性大喉囊与蹼足/轮反光片
    color change rgb red     0.91 0.23 0.20 ;# 喙端钩甲/骑行小帽/尾灯
    color change rgb tan     0.56 0.33 0.16 ;# 复古皮革座垫与把套
    color change rgb ochre   0.89 0.75 0.50 ;# 颈部暖米色过渡羽
    color change rgb blue2   0.26 0.56 0.82 ;# 喉囊里探出头的小鱼

    display projection Orthographic
    display depthcue off
    light 0 on
    light 1 on
    light 2 on
    light 3 off
}

# ------------------------------------------------------------------------------
# 5. 自行车静态结构 (仅需预编译一次) 与 动态旋转部件 (随帧相位更新)
# ------------------------------------------------------------------------------
proc ::PelicanBike::build_bicycle_static {gid} {
    variable pi

    set W_rear   {-4.20  0.00  0.00}
    set W_front  { 4.20  0.00  0.00}
    set BB       {-0.60 -0.30  0.00}
    set SeatTop  {-1.70  2.70  0.00}
    set SeatMnt  {-1.95  3.48  0.00}
    set HeadBot  { 3.15  2.15  0.00}
    set HeadTop  { 2.80  3.25  0.00}
    set ForkCrn  { 3.32  1.80  0.00}

    # 前后车轮静态圆环部件：轮胎圆环、轮圈圆环、花鼓筒
    foreach w_spec [list [list $W_rear 0.42] [list $W_front 0.38]] {
        lassign $w_spec center hub_half_w
        lassign $center cx cy cz

        g $gid color black
        g $gid material AOChalky
        draw_torus_xy $gid $center 2.20 0.24 32 12

        g $gid color silver
        g $gid material BrushedMetal
        draw_torus_xy $gid $center 1.94 0.10 28 10

        set p_hub_l [list $cx $cy [expr {$cz - $hub_half_w}]]
        set p_hub_r [list $cx $cy [expr {$cz + $hub_half_w}]]
        g $gid cylinder $p_hub_l $p_hub_r radius 0.16 resolution 16 filled yes
        g $gid cylinder \
            [list $cx $cy [expr {$cz - $hub_half_w * 0.65}]] \
            [list $cx $cy [expr {$cz - $hub_half_w * 0.52}]] \
            radius 0.30 resolution 18 filled yes
        g $gid cylinder \
            [list $cx $cy [expr {$cz + $hub_half_w * 0.52}]] \
            [list $cx $cy [expr {$cz + $hub_half_w * 0.65}]] \
            radius 0.30 resolution 18 filled yes
    }

    # 蓝绿色金属菱形车架
    g $gid color cyan
    g $gid material Glossy

    draw_capsule $gid $BB $SeatTop 0.17 20
    draw_capsule $gid $BB {2.98 2.62 0.00} 0.19 20
    draw_capsule $gid $SeatTop {2.86 3.02 0.00} 0.16 20
    draw_capsule $gid $HeadBot $HeadTop 0.21 20

    g $gid cylinder {-0.60 -0.30 -0.32} {-0.60 -0.30 0.32} radius 0.25 resolution 20 filled yes

    foreach side {-1.0 1.0} {
        set z_bb   [expr {$side * 0.22}]
        set z_seat [expr {$side * 0.16}]
        set z_drop [expr {$side * 0.40}]
        set p_drop [list -4.20 0.00 $z_drop]

        draw_frustum $gid [list -0.60 -0.30 $z_bb] $p_drop 0.13 0.09 16 1
        draw_frustum $gid [list -1.70  2.70 $z_seat] $p_drop 0.11 0.08 16 1

        g $gid color silver
        g $gid material BrushedMetal
        g $gid sphere [list -4.20 0.00 [expr {$side * 0.45}]] radius 0.14 resolution 14
        g $gid color cyan
        g $gid material Glossy
    }

    # 前叉
    draw_capsule $gid $HeadBot $ForkCrn 0.16 18
    draw_capsule $gid {3.32 1.80 -0.34} {3.32 1.80 0.34} 0.14 18
    foreach side {-1.0 1.0} {
        set z_f [expr {$side * 0.36}]
        draw_frustum $gid [list 3.32 1.80 $z_f] [list 4.20 0.00 $z_f] 0.14 0.09 16 1
        g $gid color silver
        g $gid material BrushedMetal
        g $gid sphere [list 4.20 0.00 [expr {$side * 0.41}]] radius 0.13 resolution 14
        g $gid color cyan
        g $gid material Glossy
    }

    # 前后挡泥板與尾灯
    g $gid color cyan
    g $gid material Glossy
    set n_fend 20
    for {set i 0} {$i < $n_fend} {incr i} {
        set a0 [expr {(32.0 + 126.0 * $i / double($n_fend)) * $pi / 180.0}]
        set a1 [expr {(32.0 + 126.0 * ($i + 1) / double($n_fend)) * $pi / 180.0}]
        set p0 [list [expr {-4.20 + 2.54 * cos($a0)}] [expr {2.54 * sin($a0)}] 0.0]
        set p1 [list [expr {-4.20 + 2.54 * cos($a1)}] [expr {2.54 * sin($a1)}] 0.0]
        draw_capsule $gid $p0 $p1 0.12 12
    }
    for {set i 0} {$i < $n_fend} {incr i} {
        set a0 [expr {(50.0 + 108.0 * $i / double($n_fend)) * $pi / 180.0}]
        set a1 [expr {(50.0 + 108.0 * ($i + 1) / double($n_fend)) * $pi / 180.0}]
        set p0 [list [expr {4.20 + 2.54 * cos($a0)}] [expr {2.54 * sin($a0)}] 0.0]
        set p1 [list [expr {4.20 + 2.54 * cos($a1)}] [expr {2.54 * sin($a1)}] 0.0]
        draw_capsule $gid $p0 $p1 0.12 12
    }
    g $gid color red
    g $gid material HardPlastic
    g $gid sphere {-6.40 1.32 0.00} radius 0.14 resolution 14

    # 座管与皮革座垫
    g $gid color silver
    g $gid material BrushedMetal
    draw_capsule $gid $SeatTop $SeatMnt 0.12 16
    g $gid cylinder {-1.68 2.66 0.00} {-1.74 2.82 0.00} radius 0.20 resolution 16 filled yes

    g $gid color tan
    g $gid material Opaque
    draw_bezier_tube $gid \
        {-1.15 3.55 0.00} {-1.55 3.54 0.00} {-2.05 3.58 0.00} {-2.45 3.68 0.00} \
        0.10 0.14  0.22 0.62  12 16 1

    # 把立、燕把、把套与金色小车铃
    g $gid color silver
    g $gid material BrushedMetal
    set StemTop {2.52 4.32 0.00}
    set StemFwd {2.82 4.44 0.00}
    draw_capsule $gid $HeadTop $StemTop 0.13 16
    draw_capsule $gid $StemTop $StemFwd 0.14 16

    foreach side {-1.0 1.0} {
        g $gid color silver
        g $gid material BrushedMetal
        set p0 {2.82 4.44 0.00}
        set p1 [list 2.88 4.56 [expr {$side * 0.65}]]
        set p2 [list 2.58 4.58 [expr {$side * 1.25}]]
        set p3 [list 2.15 4.52 [expr {$side * 1.62}]]
        draw_bezier_tube $gid $p0 $p1 $p2 $p3 0.11 0.11 0.11 0.11 10 14 1

        g $gid color tan
        g $gid material Opaque
        set g_start [list 2.22 4.53 [expr {$side * 1.52}]]
        set g_end   [list 1.65 4.46 [expr {$side * 1.92}]]
        draw_capsule $gid $g_start $g_end 0.15 16
    }

    g $gid color yellow
    g $gid material Glossy
    g $gid sphere {2.56 4.72 1.15} radius 0.20 resolution 16

    # 齿盘外圈、飞轮与链条
    set z_chain 0.30
    g $gid color silver
    g $gid material BrushedMetal
    draw_torus_xy $gid [list -0.60 -0.30 $z_chain] 0.72 0.06 28 10
    draw_torus_xy $gid [list -4.20  0.00 $z_chain] 0.34 0.055 22 10

    g $gid color gray
    g $gid material BrushedMetal
    draw_capsule $gid [list -0.60  0.42 $z_chain] [list -4.20  0.34 $z_chain] 0.045 12
    draw_capsule $gid [list -0.60 -1.02 $z_chain] [list -4.20 -0.34 $z_chain] 0.045 12
    draw_torus_xy $gid [list -0.60 -0.30 $z_chain] 0.75 0.04 28 8
    draw_torus_xy $gid [list -4.20  0.00 $z_chain] 0.37 0.04 20 8
}

proc ::PelicanBike::build_wheel_dynamic {gid center R_tire r_tire R_rim hub_half_w n_spokes rot_rad} {
    variable pi
    lassign $center cx cy cz

    # 随车轮旋转的防滑胎纹圈
    g $gid color black
    g $gid material AOChalky
    for {set k 0} {$k < 36} {incr k} {
        set ang [expr {2.0 * $pi * $k / 36.0 + $rot_rad}]
        set tx [expr {$cx + ($R_tire + $r_tire * 0.72) * cos($ang)}]
        set ty [expr {$cy + ($R_tire + $r_tire * 0.72) * sin($ang)}]
        set p_l [list $tx $ty [expr {$cz - $r_tire * 0.55}]]
        set p_r [list $tx $ty [expr {$cz + $r_tire * 0.55}]]
        g $gid cylinder $p_l $p_r radius 0.045 resolution 8 filled yes
    }

    # 随轮旋转的气门嘴与交叉编织金属辐条
    g $gid color silver
    g $gid material BrushedMetal
    set v_ang [expr {-0.5 * $pi + $rot_rad}]
    set vx0 [expr {$cx + ($R_rim - 0.05) * cos($v_ang)}]
    set vy0 [expr {$cy + ($R_rim - 0.05) * sin($v_ang)}]
    set vx1 [expr {$cx + ($R_rim - 0.34) * cos($v_ang)}]
    set vy1 [expr {$cy + ($R_rim - 0.34) * sin($v_ang)}]
    g $gid cylinder [list $vx0 $vy0 $cz] [list $vx1 $vy1 $cz] radius 0.050 resolution 10 filled yes

    set fl_z_l [expr {$cz - $hub_half_w * 0.58}]
    set fl_z_r [expr {$cz + $hub_half_w * 0.58}]
    set r_flange 0.25
    for {set s 0} {$s < $n_spokes} {incr s} {
        set a_rim [expr {2.0 * $pi * $s / double($n_spokes) + $rot_rad}]
        set delta [expr {($s % 2 == 0) ? 0.45 : -0.45}]
        set a_hub [expr {$a_rim + $delta}]
        set rx [expr {$cx + ($R_rim - 0.05) * cos($a_rim)}]
        set ry [expr {$cy + ($R_rim - 0.05) * sin($a_rim)}]
        if {$s % 2 == 0} {
            set hx [expr {$cx + $r_flange * cos($a_hub)}]
            set hy [expr {$cy + $r_flange * sin($a_hub)}]
            set p_h [list $hx $hy $fl_z_r]
            set p_r [list $rx $ry [expr {$cz + 0.03}]]
        } else {
            set hx [expr {$cx + $r_flange * cos($a_hub)}]
            set hy [expr {$cy + $r_flange * sin($a_hub)}]
            set p_h [list $hx $hy $fl_z_l]
            set p_r [list $rx $ry [expr {$cz - 0.03}]]
        }
        g $gid cylinder $p_h $p_r radius 0.034 resolution 8 filled yes
    }

    # 双对称橙色辐条反光片
    g $gid color orange
    g $gid material Glossy
    foreach refl_off {0.35 3.49159} {
        set ra [expr {$rot_rad + $refl_off}]
        set rfx0 [expr {$cx + 1.22 * cos($ra)}]
        set rfy0 [expr {$cy + 1.22 * sin($ra)}]
        set rfx1 [expr {$cx + 1.54 * cos($ra)}]
        set rfy1 [expr {$cy + 1.54 * sin($ra)}]
        draw_capsule $gid [list $rfx0 $rfy0 $cz] [list $rfx1 $rfy1 $cz] 0.085 12
    }
}

proc ::PelicanBike::build_bicycle_dynamic {gid phase_rad} {
    variable pi
    set wheel_rot [expr {-$phase_rad}]

    build_wheel_dynamic $gid {-4.20 0.00 0.00} 2.20 0.24 1.94 0.42 12 $wheel_rot
    build_wheel_dynamic $gid { 4.20 0.00 0.00} 2.20 0.24 1.94 0.38 12 $wheel_rot

    # 地面向后流动的速度标线
    g $gid color gray
    g $gid material Opaque
    set dash_pitch 3.20
    set shift [expr {($phase_rad / (2.0 * $pi)) * $dash_pitch}]
    for {set d -2} {$d <= 2} {incr d} {
        set x_c [expr {$d * $dash_pitch - $shift}]
        draw_capsule $gid [list [expr {$x_c - 0.55}] -2.48 0.00] [list [expr {$x_c + 0.55}] -2.48 0.00] 0.045 10
    }

    # 旋转牙盘五爪、左右曲柄与水平踏板
    set z_chain 0.30
    g $gid color silver
    g $gid material BrushedMetal
    for {set k 0} {$k < 5} {incr k} {
        set a [expr {2.0 * $pi * $k / 5.0 + 0.3 - $phase_rad}]
        draw_capsule $gid \
            [list -0.60 -0.30 $z_chain] \
            [list [expr {-0.60 + 0.70 * cos($a)}] [expr {-0.30 + 0.70 * sin($a)}] $z_chain] \
            0.055 10
    }

    set L_crank 1.06
    set ang_R [expr {35.0 * $pi / 180.0 - $phase_rad}]
    set ang_L [expr {$ang_R + $pi}]

    set pr_x [expr {-0.60 + $L_crank * cos($ang_R)}]
    set pr_y [expr {-0.30 + $L_crank * sin($ang_R)}]
    set pl_x [expr {-0.60 + $L_crank * cos($ang_L)}]
    set pl_y [expr {-0.30 + $L_crank * sin($ang_L)}]

    draw_capsule $gid {-0.60 -0.30 0.38} [list $pr_x $pr_y 0.42] 0.10 14
    draw_capsule $gid [list $pr_x $pr_y 0.42] [list $pr_x $pr_y 0.96] 0.06 12
    draw_capsule $gid {-0.60 -0.30 -0.38} [list $pl_x $pl_y -0.42] 0.10 14
    draw_capsule $gid [list $pl_x $pl_y -0.42] [list $pl_x $pl_y -0.96] 0.06 12

    g $gid color black
    g $gid material HardPlastic
    foreach p_info [list [list $pr_x $pr_y 1.0] [list $pl_x $pl_y -1.0]] {
        lassign $p_info px py sgn
        set z_in  [expr {$sgn * 0.48}]
        set z_out [expr {$sgn * 0.96}]
        draw_capsule $gid [list [expr {$px - 0.26}] $py $z_in]  [list [expr {$px + 0.26}] $py $z_in]  0.075 12
        draw_capsule $gid [list [expr {$px - 0.26}] $py $z_out] [list [expr {$px + 0.26}] $py $z_out] 0.075 12
        draw_capsule $gid [list [expr {$px - 0.26}] $py $z_in]  [list [expr {$px - 0.26}] $py $z_out] 0.075 12
        draw_capsule $gid [list [expr {$px + 0.26}] $py $z_in]  [list [expr {$px + 0.26}] $py $z_out] 0.075 12
        draw_capsule $gid [list $px $py $z_in]                  [list $px $py $z_out]                 0.080 12
    }
}

# ------------------------------------------------------------------------------
# 6. 随骑行弹性抖动的 3D 鹈鹕大喉囊与全身逆运动学姿态
# ------------------------------------------------------------------------------
proc ::PelicanBike::build_gular_pouch {gid y_bob pouch_sway} {
    variable pi
    set u_steps 18
    set v_steps 12

    set x0 -0.35
    set y0 [expr {7.22 + $y_bob}]
    set x1  3.05
    set y1 [expr {7.05 + $y_bob}]

    set depth_scale [expr {1.50 + $pouch_sway}]

    set grid_pts {}
    for {set i 0} {$i <= $u_steps} {incr i} {
        set u [expr {double($i) / double($u_steps)}]
        set x_top [expr {(1.0 - $u) * $x0 + $u * $x1}]
        set y_top [expr {(1.0 - $u) * $y0 + $u * $y1}]

        set half_w  [expr {0.45 * pow(sin($pi * pow($u, 0.72)), 0.78) * (1.0 - 0.15 * $u)}]
        set profile [expr {sin($pi * pow($u, 0.68))}]
        set depth   [expr {$depth_scale * pow($profile, 1.35) * (1.0 + 0.22 * sin($pi * (1.0 - $u)))}]
        set x_belly_shift [expr {-0.22 * pow($profile, 1.5)}]

        set row {}
        for {set j 0} {$j <= $v_steps} {incr j} {
            set v [expr {double($j) / double($v_steps)}]
            set theta [expr {$pi * $v}]

            set lat [expr {-cos($theta)}]
            set sag [expr {sin($theta)}]

            set pleat [expr {1.0 + 0.035 * cos(6.0 * $theta) * $sag * $profile}]
            set px [expr {$x_top + $x_belly_shift * ($sag * $sag)}]
            set py [expr {$y_top - $depth * pow($sag, 0.80) * $pleat}]
            set pz [expr {$half_w * $lat * (1.0 + 0.18 * $sag) * $pleat}]

            lappend row [list $px $py $pz]
        }
        lappend grid_pts $row
    }

    set grid_nrms {}
    for {set i 0} {$i <= $u_steps} {incr i} {
        set im [expr {$i > 0 ? $i - 1 : $i}]
        set ip [expr {$i < $u_steps ? $i + 1 : $i}]
        set row_n {}
        for {set j 0} {$j <= $v_steps} {incr j} {
            set jm [expr {$j > 0 ? $j - 1 : $j}]
            set jp [expr {$j < $v_steps ? $j + 1 : $j}]
            set du [vsub [lindex $grid_pts $ip $j] [lindex $grid_pts $im $j]]
            set dv [vsub [lindex $grid_pts $i $jp] [lindex $grid_pts $i $jm]]
            set nrm [vnorm [vcross $du $dv]]
            if {[vlen $nrm] < 1.0e-5} {
                set nrm {0.0 -1.0 0.0}
            }
            lappend row_n $nrm
        }
        lappend grid_nrms $row_n
    }

    g $gid color orange
    g $gid material HardPlastic
    for {set i 0} {$i < $u_steps} {incr i} {
        set i1 [expr {$i + 1}]
        set pA [lindex $grid_pts $i]
        set pB [lindex $grid_pts $i1]
        set nA [lindex $grid_nrms $i]
        set nB [lindex $grid_nrms $i1]
        for {set j 0} {$j < $v_steps} {incr j} {
            set j1 [expr {$j + 1}]
            g $gid trinorm \
                [lindex $pA $j] [lindex $pB $j] [lindex $pB $j1] \
                [lindex $nA $j] [lindex $nB $j] [lindex $nB $j1]
            g $gid trinorm \
                [lindex $pA $j] [lindex $pB $j1] [lindex $pA $j1] \
                [lindex $nA $j] [lindex $nB $j1] [lindex $nA $j1]
        }
    }

    foreach side {-1.0 1.0} {
        draw_bezier_tube $gid \
            [list -0.35 [expr {7.24 + $y_bob}] [expr {$side * 0.42}]] \
            [list  0.75 [expr {7.16 + $y_bob}] [expr {$side * 0.46}]] \
            [list  2.05 [expr {7.10 + $y_bob}] [expr {$side * 0.28}]] \
            [list  3.05 [expr {7.05 + $y_bob}] 0.00] \
            0.075 0.075  0.045 0.045  12 12 1
    }
}

# 鹈鹕静态上身部件 (躯干、S 型长颈、头颅、羽冠、骑行小帽、双眼、长上喙、下颌弓、双翼、小鱼躯干)
proc ::PelicanBike::build_pelican_static {gid} {
    # A. 躯干
    g $gid color white
    g $gid material AOChalky

    set u_torso [vnorm {0.92  0.39  0.00}]
    set v_torso [vnorm {-0.39 0.92  0.00}]
    set w_torso {0.00 0.00 1.00}
    draw_ellipsoid $gid {-1.52 4.68 0.00} {1.62 1.08 1.04} $u_torso $v_torso $w_torso 24 16
    draw_ellipsoid $gid {-0.72 5.05 0.00} {0.95 0.86 0.88} {0.80 0.60 0.00} {-0.60 0.80 0.00} {0.0 0.0 1.0} 20 14
    draw_ellipsoid $gid {-1.78 3.98 0.00} {0.90 0.62 0.78} {0.98 -0.20 0.00} {0.20 0.98 0.00} {0.0 0.0 1.0} 18 12

    # B. S 型长颈
    g $gid color white
    g $gid material AOChalky
    draw_bezier_tube $gid \
        {-0.58 5.22 0.00} \
        {-1.38 5.88 0.00} \
        {-1.18 6.85 0.00} \
        {-0.38 7.45 0.00} \
        0.54 0.52  0.40 0.39  18 18 1

    g $gid color ochre
    draw_bezier_tube $gid \
        {-0.46 5.38 0.00} \
        {-1.12 5.95 0.00} \
        {-0.95 6.72 0.00} \
        {-0.26 7.22 0.00} \
        0.34 0.36  0.26 0.28  14 14 0

    # C. 头部、羽冠、骑行小帽、眼睛、上喙
    g $gid color white
    g $gid material AOChalky
    draw_ellipsoid $gid {-0.30 7.62 0.00} {0.62 0.50 0.48} {0.99 -0.12 0.00} {0.12 0.99 0.00} {0.0 0.0 1.0} 20 14

    foreach crest_spec {
        {-0.72 7.75  0.00 -1.42 7.98  0.00 0.13 0.03}
        {-0.75 7.62  0.10 -1.48 7.74  0.16 0.12 0.03}
        {-0.75 7.62 -0.10 -1.48 7.74 -0.16 0.12 0.03}
        {-0.78 7.48  0.00 -1.38 7.50  0.00 0.11 0.03}
    } {
        lassign $crest_spec x1 y1 z1 x2 y2 z2 c_r1 c_r2
        draw_frustum $gid [list $x1 $y1 $z1] [list $x2 $y2 $z2] $c_r1 $c_r2 12 1
    }

    g $gid color red
    g $gid material HardPlastic
    draw_ellipsoid $gid {-0.34 8.00 0.00} {0.48 0.24 0.42} {0.99 -0.12 0.00} {0.12 0.99 0.00} {0.0 0.0 1.0} 18 12
    draw_ellipsoid $gid { 0.12 7.96 0.00} {0.32 0.07 0.30} {0.98 -0.20 0.00} {0.20 0.98 0.00} {0.0 0.0 1.0} 16 10
    g $gid color yellow
    g $gid sphere {-0.36 8.23 0.00} radius 0.065 resolution 12

    foreach side {-1.0 1.0} {
        g $gid color yellow
        g $gid material HardPlastic
        g $gid sphere [list -0.05 7.70 [expr {$side * 0.36}]] radius 0.16 resolution 14

        g $gid color black
        g $gid material Glossy
        g $gid sphere [list -0.03 7.71 [expr {$side * 0.43}]] radius 0.10 resolution 14

        g $gid color white
        g $gid material Glossy
        g $gid sphere [list  0.01 7.74 [expr {$side * 0.49}]] radius 0.038 resolution 10
    }

    g $gid color yellow
    g $gid material HardPlastic
    draw_bezier_tube $gid \
        {-0.05 7.54 0.00} {1.00 7.46 0.00} {2.10 7.32 0.00} {3.08 7.12 0.00} \
        0.22 0.40  0.09 0.15  16 16 1

    draw_bezier_tube $gid \
        { 0.00 7.66 0.00} {1.05 7.56 0.00} {2.10 7.40 0.00} {3.08 7.16 0.00} \
        0.10 0.12  0.06 0.07  14 12 1

    g $gid color red
    g $gid material Glossy
    draw_bezier_tube $gid \
        { 2.98 7.16 0.00} {3.16 7.12 0.00} {3.24 6.98 0.00} {3.16 6.80 0.00} \
        0.10 0.11  0.025 0.025  10 12 1

    g $gid color blue2
    g $gid material Glossy
    draw_ellipsoid $gid {1.55 7.12 0.34} {0.38 0.14 0.12} {0.75 0.45 0.48} {-0.45 0.88 -0.12} {-0.48 -0.12 0.87} 14 10

    # D. 双翼前伸握持车把
    foreach side {-1.0 1.0} {
        set p_shoulder [list -0.82 5.08 [expr {$side * 0.88}]]
        set p_wrist    [list  1.88 4.50 [expr {$side * 1.72}]]

        set w_c1 [list -0.35 4.85 [expr {$side * 1.42}]]
        set w_c2 [list  0.85 4.58 [expr {$side * 1.76}]]

        g $gid color white
        g $gid material AOChalky
        draw_bezier_tube $gid \
            $p_shoulder $w_c1 $w_c2 $p_wrist \
            0.38 0.28  0.22 0.16  14 14 1

        draw_ellipsoid $gid \
            [list -0.52 4.92 [expr {$side * 1.15}]] \
            {0.72 0.36 0.28} \
            [list 0.88 -0.22 [expr {$side * 0.42}]] {0.22 0.97 0.05} [list [expr {-$side * 0.42}] 0.05 0.90] 16 12

        for {set k 0} {$k < 6} {incr k} {
            set frac [expr {$k / 5.0}]
            set t_w  [expr {0.16 + 0.68 * $frac}]
            set base_pt [bezier3_pt $p_shoulder $w_c1 $w_c2 $p_wrist $t_w]
            set root [vadd $base_pt [list -0.06 -0.08 0.0]]
            set tip  [vadd $root [list [expr {-0.54 + 0.10 * $frac}] [expr {-0.28 + 0.05 * $frac}] 0.0]]
            g $gid color gray
            draw_frustum $gid $root $tip 0.10 0.042 12 1
        }

        g $gid color black
        g $gid material AOChalky
        for {set k 0} {$k < 7} {incr k} {
            set frac [expr {$k / 6.0}]
            set t_w  [expr {0.28 + 0.66 * $frac}]
            set base_pt [bezier3_pt $p_shoulder $w_c1 $w_c2 $p_wrist $t_w]
            set root [vadd $base_pt [list -0.14 -0.13 0.0]]
            set tip  [vadd $root [list [expr {-0.84 + 0.22 * $frac}] [expr {-0.44 + 0.10 * $frac}] 0.0]]
            draw_frustum $gid $root $tip 0.095 0.030 12 1
        }

        g $gid color white
        draw_ellipsoid $gid $p_wrist {0.26 0.20 0.22} {1.0 0.0 0.0} {0.0 1.0 0.0} {0.0 0.0 1.0} 14 10
        g $gid color black
        foreach f_off {
            { 0.22  0.10 -0.08}
            { 0.26 -0.04  0.00}
            { 0.20 -0.14  0.08}
        } {
            lassign $f_off dx dy dz
            set f_tip [list \
                [expr {[lindex $p_wrist 0] + $dx}] \
                [expr {[lindex $p_wrist 1] + $dy}] \
                [expr {[lindex $p_wrist 2] + $side * $dz}]]
            draw_frustum $gid $p_wrist $f_tip 0.09 0.03 10 1
        }
    }
}

# 鹈鹕动态部件 (随帧变化的双腿 2-Bone IK 蹬踏、大蹼足、喉囊呼吸抖动、尾羽摆动、鱼尾摆动)
proc ::PelicanBike::build_pelican_dynamic {gid phase_rad} {
    variable pi

    set pouch_sway [expr {0.13 * sin(2.0 * $phase_rad - 0.9)}]
    set tail_wag   [expr {0.10 * sin(2.0 * $phase_rad - 0.5)}]
    set fish_wag   [expr {0.10 * sin(4.0 * $phase_rad)}]

    # 1. 上翘尾羽扇轻摆
    for {set f -3} {$f <= 3} {incr f} {
        set z_root [expr {$f * 0.14}]
        set z_tip  [expr {$f * 0.24}]
        set y_root 4.62
        set y_tip  [expr {5.12 + 0.06 * (3 - abs($f)) + $tail_wag}]
        set x_tip  [expr {-3.82 - 0.08 * (3 - abs($f))}]

        g $gid color white
        g $gid material AOChalky
        draw_frustum $gid \
            [list -2.75 $y_root $z_root] \
            [list [expr {0.35 * (-2.75) + 0.65 * $x_tip}] [expr {0.35 * $y_root + 0.65 * $y_tip}] [expr {0.5 * ($z_root + $z_tip)}]] \
            0.18 0.13 10 1
        g $gid color black
        draw_frustum $gid \
            [list [expr {0.35 * (-2.75) + 0.65 * $x_tip}] [expr {0.35 * $y_root + 0.65 * $y_tip}] [expr {0.5 * ($z_root + $z_tip)}]] \
            [list $x_tip $y_tip $z_tip] \
            0.13 0.04 10 1
    }

    # 2. 弹性呼吸起伏的橙色大喉囊
    build_gular_pouch $gid 0.0 $pouch_sway

    # 3. 扑腾摆动的小鱼分叉尾鳍
    g $gid color blue2
    g $gid material Glossy
    draw_frustum $gid {1.80 7.26 0.48} [list 2.12 [expr {7.52 + $fish_wag}] [expr {0.68 + 0.5 * $fish_wag}]] 0.10 0.02 10 1
    draw_frustum $gid {1.80 7.26 0.48} [list 2.14 [expr {7.18 + $fish_wag}] [expr {0.72 + 0.5 * $fish_wag}]] 0.10 0.02 10 1

    # 4. 双腿双骨逆运动学 (2-Bone IK) 实时追踪旋转踏板
    set L_crank 1.06
    set ang_R [expr {35.0 * $pi / 180.0 - $phase_rad}]
    set ang_L [expr {$ang_R + $pi}]

    set pr_x [expr {-0.60 + $L_crank * cos($ang_R)}]
    set pr_y [expr {-0.30 + $L_crank * sin($ang_R)}]
    set pl_x [expr {-0.60 + $L_crank * cos($ang_L)}]
    set pl_y [expr {-0.30 + $L_crank * sin($ang_L)}]

    set hip_R   {-1.42 3.85  0.55}
    set ankle_R [list [expr {$pr_x - 0.14}] [expr {$pr_y + 0.14}]  0.72]
    set knee_R  [solve_leg_ik $hip_R $ankle_R 2.65 2.55  0.74]

    set hip_L   {-1.42 3.85 -0.55}
    set ankle_L [list [expr {$pl_x - 0.14}] [expr {$pl_y + 0.14}] -0.72]
    set knee_L  [solve_leg_ik $hip_L $ankle_L 2.65 2.55 -0.74]

    set leg_specs [list \
        [list  1.0 $hip_R $knee_R $ankle_R [list $pr_x $pr_y  0.72]] \
        [list -1.0 $hip_L $knee_L $ankle_L [list $pl_x $pl_y -0.72]] \
    ]

    foreach spec $leg_specs {
        lassign $spec side p_hip p_knee p_ankle p_pedal

        g $gid color white
        g $gid material AOChalky
        draw_frustum $gid $p_hip $p_knee 0.36 0.18 14 1

        g $gid color orange
        g $gid material HardPlastic
        draw_frustum $gid $p_knee $p_ankle 0.14 0.11 12 1

        lassign $p_pedal px py pz
        set t_in  [list [expr {$px + 0.44}] [expr {$py + 0.04}] [expr {$pz - $side * 0.24}]]
        set t_mid [list [expr {$px + 0.52}] [expr {$py + 0.03}] $pz]
        set t_out [list [expr {$px + 0.42}] [expr {$py + 0.04}] [expr {$pz + $side * 0.24}]]
        set t_bck [list [expr {$px - 0.30}] [expr {$py + 0.02}] $pz]

        draw_frustum $gid $p_ankle $t_in  0.085 0.045 12 1
        draw_frustum $gid $p_ankle $t_mid 0.090 0.045 12 1
        draw_frustum $gid $p_ankle $t_out 0.085 0.045 12 1
        draw_frustum $gid $p_ankle $t_bck 0.075 0.040 10 1

        g $gid trinorm $p_ankle $t_in  $t_mid {0.0 1.0 0.0} {0.0 1.0 0.0} {0.0 1.0 0.0}
        g $gid trinorm $p_ankle $t_mid $t_in  {0.0 -1.0 0.0} {0.0 -1.0 0.0} {0.0 -1.0 0.0}
        g $gid trinorm $p_ankle $t_mid $t_out {0.0 1.0 0.0} {0.0 1.0 0.0} {0.0 1.0 0.0}
        g $gid trinorm $p_ankle $t_out $t_mid {0.0 -1.0 0.0} {0.0 -1.0 0.0} {0.0 -1.0 0.0}
    }
}

# ------------------------------------------------------------------------------
# 7. 多帧 Molecule 构建、预编译帧缓存与 ::vmd_frame 自动追踪绑定
# ------------------------------------------------------------------------------

# 渲染或切换到指定帧号 f (0 <= f < num_frames)：仅增量替换动态部件 ID，保留静态部件常驻显存
proc ::PelicanBike::show_frame {f} {
    variable gid
    variable num_frames
    variable static_count

    if {$gid < 0 || [lsearch -exact [molinfo list] $gid] < 0} {
        return
    }
    if {$f < 0} { set f 0 }
    set idx [expr {$f % $num_frames}]

    display update off
    foreach id [lrange [graphics $gid list] $static_count end] {
        graphics $gid delete $id
    }
    ::PelicanBike::_draw_frame_$idx
    display update on
    display update
}

# ::vmd_frame($gid) 变量写入回调：当 VMD 主窗口拖动帧滑块、点击播放或调用 animate goto 时自动触发
proc ::PelicanBike::on_frame_trace {name1 name2 op} {
    variable gid
    if {$name2 != $gid} {
        return
    }
    set f $::vmd_frame($gid)
    show_frame $f
}

# 主构建入口：创建具有 n_frames 个轨迹帧的 Multi-Frame Molecule
proc ::PelicanBike::build {{n_frames 24}} {
    variable gid
    variable num_frames
    variable static_count
    variable frame_cmds
    variable view_initialized
    variable pi

    # 清理旧同名模型与旧 trace
    foreach m [molinfo list] {
        if {[molinfo $m get name] eq "Pelican_Riding_Bicycle"} {
            catch {trace remove variable ::vmd_frame($m) write ::PelicanBike::on_frame_trace}
            mol delete $m
        }
    }

    set num_frames $n_frames
    set view_initialized 0
    unset -nocomplain frame_cmds
    array set frame_cmds {}

    init_palette

    # 1) 创建空几何画布 (0 原子) 并通过 animate dup 创建 n_frames 个轨迹帧
    set gid [mol new]
    mol rename $gid "Pelican_Riding_Bicycle"
    for {set f 0} {$f < $num_frames} {incr f} {
        animate dup $gid
    }

    # 2) 构建常驻静态部件 (车架、轮圈轮胎环、鹈鹕上身/长喙/双翼) 并记录静态图元边界
    puts "Info) 正在构建静态几何底座并预编译 $num_frames 帧动态骑行姿态..."
    display update off
    build_bicycle_static $gid
    build_pelican_static $gid
    set static_count [llength [graphics $gid list]]
    display update on

    for {set f 0} {$f < $num_frames} {incr f} {
        set phase_rad [expr {2.0 * $pi * $f / double($num_frames)}]
        begin_record
        build_bicycle_dynamic $gid $phase_rad
        build_pelican_dynamic $gid $phase_rad
        set frame_cmds($f) [end_record]
        proc ::PelicanBike::_draw_frame_$f {} $frame_cmds($f)
    }

    # 3) 绘制第 0 帧并初始化最佳 3D 观察视角
    show_frame 0
    display resetview
    rotate y by -28
    rotate x by 12
    scale by 1.22
    set view_initialized 1

    # 4) 绑定 ::vmd_frame($gid) 轨迹帧同步回调，并定位到第 0 帧
    trace add variable ::vmd_frame($gid) write ::PelicanBike::on_frame_trace
    animate style Loop
    animate goto 0

    puts "=================================================================="
    puts " Multi-Frame 3D Pelican Riding a Bicycle 构建完成!"
    puts " - Molecule ID : $gid ([molinfo $gid get name])"
    puts " - 总帧数      : [molinfo $gid get numframes] frames (Frame 0 ~ [expr {$num_frames - 1}])"
    puts " - 单帧图元数  : [llength [graphics $gid list]] 个纯 3D 几何图元"
    puts " - 交互播放    : 直接点击 VMD Main 窗口右下角 Play 按钮或拖动帧滑块"
    puts " - 命令行播放  : ::PelicanBike::play 3"
    puts "=================================================================="
    return $gid
}

# 辅助命令：通过递增 VMD 轨迹帧号循环播放 n_cycles 圈
proc ::PelicanBike::play {{n_cycles 3}} {
    variable gid
    variable num_frames
    if {$gid < 0 || [lsearch -exact [molinfo list] $gid] < 0} {
        build
    }
    set total [expr {$n_cycles * $num_frames}]
    for {set step 0} {$step < $total} {incr step} {
        animate goto [expr {$step % $num_frames}]
    }
    animate goto 0
}

# 默认自动构建 24 帧多帧 Molecule
::PelicanBike::build 24
