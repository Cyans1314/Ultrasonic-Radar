; Ultrasonic Distance Measurement and Servo Control System
; Author: cyans
; Organization: Chang'an University
; Date: January 1, 2026

.386

sstack segment use16 stack
    db 512 dup(?)
sstack ends

data segment use16
    hex_tab     db '0123456789ABCDEF'
    
    seg_tab     db 3fh
                db 06h
                db 5bh
                db 4fh
                db 66h
                db 6dh
                db 7dh
                db 07h
                db 7fh
                db 6fh
                db 80h
                db 00h
    
    bit_tab     db 0dfh
                db 0efh
                db 0f7h
                db 0fbh
                db 0fdh
                db 0feh
    
    disp_buf    db 6 dup(0)
    measure_buf dw 5 dup(0)
    
    msg_time    db 0dh, 0ah, 'TIME: $'
    msg_dist    db '  DIST: $'
    msg_cm      db ' cm$'
    msg_tle     db 0dh, 0ah, 'Timeout!$'
    msg_near    db 0dh, 0ah, 'Too Near!$'
    msg_far     db 0dh, 0ah, 'Too Far!$'
    
    msg_start   db ' S:$'
    msg_end     db ' E:$'
    
    start_time  dw 0
    end_time    dw 0
    time_diff   dw 0
    last_valid  dw 0
    distance    dw 0
    
    servo_angle db 90
    servo_dir   db 0
    servo_min   equ 45
    servo_max   equ 135
    servo_step  equ 10
    
    min_valid   equ 200
    max_valid   equ 64800
data ends

code segment use16
    assume cs:code, ds:data, ss:sstack

p55_a    equ 0600h
p55_b    equ 0602h
p55_c    equ 0604h
p55_ctl  equ 0606h

p54_cnt0 equ 0640h
p54_ctl  equ 0646h

start:
    mov ax, data
    mov ds, ax

    mov dx, p55_ctl
    mov al, 88h
    out dx, al

    mov dx, p55_c
    mov al, 0
    out dx, al
    
    mov dx, p55_a
    mov al, 0ffh
    out dx, al

    mov servo_angle, 90
    mov servo_dir, 0
    call servo_init

    mov dx, p54_ctl
    mov al, 34h
    out dx, al

    mov dx, p54_cnt0
    mov al, 0ffh
    out dx, al
    out dx, al

main_loop:
    call do_measure_filtered
    
    cmp ax, 0ffffh
    je show_timeout
    
    cmp ax, min_valid
    jb show_too_near
    
    cmp ax, max_valid
    ja show_too_far
    
    mov time_diff, ax
    mov last_valid, ax

    mov bx, 10
    mul bx
    mov bx, 108
    div bx
    mov distance, ax
    
    call update_disp

    lea dx, msg_start
    mov ah, 09h
    int 21h
    mov bx, start_time
    call print_hex
    
    lea dx, msg_end
    mov ah, 09h
    int 21h
    mov bx, end_time
    call print_hex

    lea dx, msg_time
    mov ah, 09h
    int 21h
    mov bx, time_diff
    call print_hex

    push ax
    lea dx, msg_dist
    mov ah, 09h
    int 21h
    mov ax, distance
    call print_dec_1
    
    lea dx, msg_cm
    mov ah, 09h
    int 21h
    pop ax

    jmp loop_end

show_too_near:
    lea dx, msg_near
    mov ah, 09h
    int 21h
    jmp loop_end

show_too_far:
    lea dx, msg_far
    mov ah, 09h
    int 21h
    jmp loop_end

show_timeout:
    lea dx, msg_tle
    mov ah, 09h
    int 21h

loop_end:
    mov bx, 10
refresh_loop:
    push bx
    call refresh_led
    call servo_pulse
    pop bx
    dec bx
    jnz refresh_loop
    
    call servo_step_move
    
    jmp main_loop

do_measure proc
    push bx
    push cx
    push dx

    mov dx, p54_ctl
    mov al, 34h
    out dx, al
    
    mov dx, p54_cnt0
    mov al, 0ffh
    out dx, al
    out dx, al
    
    nop
    nop
    nop
    nop

    mov dx, p55_c
    mov al, 01h
    out dx, al
    
    mov cx, 20
trig_delay:
    nop
    loop trig_delay
    
    xor al, al
    out dx, al

    mov dx, p55_c
    mov cx, 0ffffh
    
wait_rise:
    in al, dx
    test al, 10h
    jnz got_rise
    dec cx
    jnz wait_rise
    
    mov ax, 0ffffh
    jmp measure_done

got_rise:
    mov dx, p54_ctl
    xor al, al
    out dx, al
    mov dx, p54_cnt0
    in al, dx
    mov bl, al
    in al, dx
    mov bh, al
    mov start_time, bx

    mov dx, p55_c
    mov cx, 0ffffh
    
wait_fall:
    in al, dx
    test al, 10h
    jz got_fall_check
    dec cx
    jnz wait_fall
    
    mov ax, 0ffffh
    jmp measure_done

got_fall_check:
    in al, dx
    test al, 10h
    jnz wait_fall

got_fall:
    mov dx, p54_ctl
    xor al, al
    out dx, al
    mov dx, p54_cnt0
    in al, dx
    mov bl, al
    in al, dx
    mov bh, al
    mov end_time, bx

    mov ax, start_time
    sub ax, end_time

measure_done:
    pop dx
    pop cx
    pop bx
    ret
do_measure endp

do_measure_filtered proc
    push bx
    push cx
    push dx
    push si
    push di
    
    lea si, measure_buf
    mov cx, 5
    
mf_loop:
    push cx
    push si
    call do_measure
    pop si
    pop cx
    
    cmp ax, 0ffffh
    je mf_timeout
    
    mov [si], ax
    add si, 2
    loop mf_loop
    
    mov cx, 4
mf_outer:
    push cx
    lea si, measure_buf
    mov di, cx
mf_inner:
    mov ax, [si]
    mov bx, [si+2]
    cmp ax, bx
    jbe mf_no_swap
    mov [si], bx
    mov [si+2], ax
mf_no_swap:
    add si, 2
    dec di
    jnz mf_inner
    pop cx
    loop mf_outer
    
    lea si, measure_buf
    mov ax, [si+4]
    jmp mf_done
    
mf_timeout:
    mov ax, 0ffffh
    
mf_done:
    pop di
    pop si
    pop dx
    pop cx
    pop bx
    ret
do_measure_filtered endp

print_hex proc
    push ax
    push bx
    push cx
    push dx
    push si

    mov si, bx
    mov ch, 4

hex_loop:
    mov cl, 4
    rol si, cl
    mov ax, si
    and al, 0fh
    
    lea bx, hex_tab
    xlat
    
    mov dl, al
    mov ah, 02h
    int 21h
    
    dec ch
    jnz hex_loop

    pop si
    pop dx
    pop cx
    pop bx
    pop ax
    ret
print_hex endp

print_dec proc
    push ax
    push bx
    push cx
    push dx

    mov bx, 10
    xor cx, cx

dec_loop:
    xor dx, dx
    div bx
    push dx
    inc cx
    test ax, ax
    jnz dec_loop

print_digits:
    pop dx
    add dl, '0'
    mov ah, 02h
    int 21h
    loop print_digits

    pop dx
    pop cx
    pop bx
    pop ax
    ret
print_dec endp

print_dec_1 proc
    push ax
    push bx
    push cx
    push dx

    mov bx, 10
    xor dx, dx
    div bx
    push dx

    call print_dec

    mov dl, '.'
    mov ah, 02h
    int 21h

    pop dx
    add dl, '0'
    mov ah, 02h
    int 21h

    pop dx
    pop cx
    pop bx
    pop ax
    ret
print_dec_1 endp

update_disp proc
    push ax
    push bx
    push dx
    push si
    
    mov ax, distance
    lea si, disp_buf
    mov bx, 10
    
    xor dx, dx
    div bx
    mov [si], dl
    
    mov byte ptr [si+1], 10
    
    xor dx, dx
    div bx
    mov [si+2], dl
    
    xor dx, dx
    div bx
    mov [si+3], dl
    
    xor dx, dx
    div bx
    mov [si+4], dl
    
    mov byte ptr [si+5], 11
    
    pop si
    pop dx
    pop bx
    pop ax
    ret
update_disp endp

refresh_led proc
    push ax
    push bx
    push cx
    push dx
    push si
    
    lea si, disp_buf
    mov dl, 0dfh
    mov cx, 6
    
scan_loop:
    mov al, dl
    push dx
    mov dx, p55_a
    out dx, al
    
    mov al, [si]
    and ax, 00ffh
    
    mov bx, offset seg_tab
    add bx, ax
    mov al, [bx]
    
    mov dx, p55_b
    out dx, al
    
    call scan_dally
    
    inc si
    pop dx
    mov al, dl
    test al, 01h
    jz scan_done
    ror al, 1
    mov dl, al
    loop scan_loop
    
scan_done:
    pop si
    pop dx
    pop cx
    pop bx
    pop ax
    ret
refresh_led endp

scan_dally proc
    push cx
    push ax
    mov cx, 6
sd_t1:
    mov ax, 009fh
sd_t2:
    dec ax
    jnz sd_t2
    loop sd_t1
    pop ax
    pop cx
    ret
scan_dally endp

servo_init proc
    push cx
    mov cx, 25
init_loop:
    call servo_pulse
    loop init_loop
    pop cx
    ret
servo_init endp

servo_pulse proc
    push ax
    push bx
    push cx
    push dx
    
    mov al, servo_angle
    xor ah, ah
    mov bx, 11
    mul bx
    add ax, 500
    mov bx, ax
    
    mov dx, p55_c
    in al, dx
    or al, 02h
    out dx, al
    
    mov cx, bx
    call delay_us
    
    mov dx, p55_c
    in al, dx
    and al, 0fdh
    out dx, al
    
    mov ax, 20000
    sub ax, bx
    mov cx, ax
    call delay_us
    
    pop dx
    pop cx
    pop bx
    pop ax
    ret
servo_pulse endp

servo_step_move proc
    push ax
    
    mov al, servo_dir
    test al, al
    jnz step_dec
    
step_inc:
    mov al, servo_angle
    add al, servo_step
    cmp al, servo_max
    jbe save_inc
    mov al, servo_max
    mov servo_dir, 1
save_inc:
    mov servo_angle, al
    jmp step_done
    
step_dec:
    mov al, servo_angle
    sub al, servo_step
    cmp al, servo_min
    jae save_dec
    mov al, servo_min
    mov servo_dir, 0
save_dec:
    mov servo_angle, al
    
step_done:
    pop ax
    ret
servo_step_move endp

delay_us proc
    push cx
    
    jcxz du_done
    
    shr cx, 3
    
    jcxz du_done
    
du_loop:
    nop
    loop du_loop
    
du_done:
    pop cx
    ret
delay_us endp

code ends
end start
