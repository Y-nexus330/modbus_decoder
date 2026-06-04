# verify.ps1
# -----------------------------------------------------------------------------
#  PowerShell mirror of the C decoder. Re-implements mb_crc16() + the same
#  validation rules as mb_feed_frame() + the FC03/04/06/16 + exception decoders,
#  and feeds the same 14 test vectors. Output mirrors what test_decode.exe
#  would print so you can sanity-check the C decoder without a host compiler.
# -----------------------------------------------------------------------------

function MbCrc16([byte[]]$buf) {
    $crc = [uint16]0xFFFF
    foreach ($b in $buf) {
        $crc = $crc -bxor [uint16]$b
        for ($i = 0; $i -lt 8; $i++) {
            if (($crc -band 1) -ne 0) { $crc = ($crc -shr 1) -bxor 0xA001 }
            else                       { $crc =  $crc -shr 1 }
            $crc = [uint16]($crc -band 0xFFFF)
        }
    }
    return [uint16]($crc -band 0xFFFF)
}

function Be16([byte[]]$b, [int]$o) {
    return [uint16]((([uint16]$b[$o]) -shl 8) -bor [uint16]$b[$o+1])
}

function FcName([byte]$fc) {
    switch ($fc -band 0x7F) {
        0x01 {"Read Coils"}
        0x02 {"Read Discrete Inputs"}
        0x03 {"Read Holding Registers"}
        0x04 {"Read Input Registers"}
        0x05 {"Write Single Coil"}
        0x06 {"Write Single Register"}
        0x0F {"Write Multiple Coils"}
        0x10 {"Write Multiple Registers"}
        0x17 {"Read/Write Multiple Registers"}
        default {"User/vendor FC"}
    }
}

function ExName([byte]$ec) {
    switch ($ec) {
        0x01 {"illegal function"}
        0x02 {"illegal data address"}
        0x03 {"illegal data value"}
        0x04 {"server device failure"}
        0x05 {"acknowledge"}
        0x06 {"server device busy"}
        0x07 {"negative acknowledge"}
        0x08 {"memory parity error"}
        0x0A {"gateway path unavailable"}
        0x0B {"gateway target failed to respond"}
        default {"vendor-defined exception"}
    }
}

function DecodeFrame([byte[]]$frame, [string]$role) {
    $r = [ordered]@{ status='OK'; fc=0; is_exception=$false; is_response=($role -eq 'MASTER'); details=$null }
    $len = $frame.Length
    if ($len -lt 4)   { $r.status = 'TOO_SHORT'; return $r }
    if ($len -gt 256) { $r.status = 'TOO_LONG';  return $r }

    $calc = MbCrc16 ($frame[0..($len-3)])
    $wire = [uint16]((([uint16]$frame[$len-1]) -shl 8) -bor [uint16]$frame[$len-2])
    if ($calc -ne $wire) { $r.status = 'BAD_CRC'; return $r }

    $r.slave = $frame[0]
    $rawFc   = $frame[1]
    $r.is_exception = (($rawFc -band 0x80) -ne 0)
    $r.fc    = [byte]($rawFc -band 0x7F)
    $blen    = $len - 4

    if ($r.is_exception) {
        if ($blen -ne 1) { $r.status = 'TOO_SHORT'; return $r }
        $r.is_response = $true
        $r.details = "exception 0x{0:X2} ({1})" -f $frame[2], (ExName $frame[2])
        return $r
    }

    $body = $frame[2..($len-3)]
    switch ($r.fc) {
        0x03 { return DecodeRead $body $blen $r }
        0x04 { return DecodeRead $body $blen $r }
        0x06 { return DecodeWriteSingle $body $blen $r }
        0x10 { return DecodeWriteMulti $body $blen $r }
        default { $r.status = 'UNKNOWN_FC'; return $r }
    }
}

function DecodeRead([byte[]]$p, [int]$n, $r) {
    if ($r.is_response) {
        if ($n -lt 1) { $r.status='TOO_SHORT'; return $r }
        $bc = $p[0]
        if ($bc + 1 -ne $n -or $bc -eq 0 -or ($bc -band 1)) { $r.status='BAD_BYTECOUNT'; return $r }
        $qty = $bc / 2
        $regs = @(); for ($i=0; $i -lt $qty; $i++) { $regs += ('0x{0:X4}' -f (Be16 $p (1 + $i*2))) }
        $r.details = "{0} registers: {1}" -f $qty, ($regs -join ' ')
    } else {
        if ($n -ne 4) { $r.status='TOO_SHORT'; return $r }
        $qty = Be16 $p 2
        if ($qty -lt 1 -or $qty -gt 125) { $r.status='BAD_QUANTITY'; return $r }
        $r.details = "start=0x{0:X4} qty={1}" -f (Be16 $p 0),$qty
    }
    return $r
}
function DecodeWriteSingle([byte[]]$p, [int]$n, $r) {
    if ($n -ne 4) { $r.status='TOO_SHORT'; return $r }
    $r.details = "addr=0x{0:X4} value=0x{1:X4}" -f (Be16 $p 0),(Be16 $p 2)
    return $r
}
function DecodeWriteMulti([byte[]]$p, [int]$n, $r) {
    if ($r.is_response) {
        if ($n -ne 4) { $r.status='TOO_SHORT'; return $r }
        $qty = Be16 $p 2
        if ($qty -lt 1 -or $qty -gt 123) { $r.status='BAD_QUANTITY'; return $r }
        $r.details = "ack: start=0x{0:X4} qty={1}" -f (Be16 $p 0),$qty
    } else {
        if ($n -lt 5) { $r.status='TOO_SHORT'; return $r }
        $qty = Be16 $p 2; $bc = $p[4]
        if ($qty -lt 1 -or $qty -gt 123)    { $r.status='BAD_QUANTITY';  return $r }
        if ($bc -ne ($qty*2))               { $r.status='BAD_BYTECOUNT'; return $r }
        if (($bc + 5) -ne $n)               { $r.status='BAD_BYTECOUNT'; return $r }
        $regs = @(); for ($i=0; $i -lt [Math]::Min($qty,6); $i++) { $regs += ('[{0}]=0x{1:X4}' -f $i,(Be16 $p (5 + $i*2))) }
        $more = if ($qty -gt 6) { ' ...' } else { '' }
        $r.details = "start=0x{0:X4} qty={1} BC={2} data: {3}{4}" -f (Be16 $p 0),$qty,$bc,($regs -join ' '),$more
    }
    return $r
}

# --------- vectors (same as captured_frames.h) ---------
$V = @(
  @{n='A1 FC03 req  addr=0x1879 qty=3';      f=@(0x01,0x03,0x18,0x79,0x00,0x03,0xD2,0xB2);                                                                                                                                                                       role='SLAVE';  e='OK';            fc=0x03; ex=$false},
  @{n='A2 FC03 resp 3 regs';                 f=@(0x01,0x03,0x06,0x00,0x03,0x00,0x00,0x00,0x32,0xE4,0xA0);                                                                                                                                                         role='MASTER'; e='OK';            fc=0x03; ex=$false},
  @{n='A3 FC03 req  addr=0x13F9 qty=83';     f=@(0x01,0x03,0x13,0xF9,0x00,0x53,0xD1,0x42);                                                                                                                                                                       role='SLAVE';  e='OK';            fc=0x03; ex=$false},
  @{n='A4 FC03 resp 1 reg=0x0001';           f=@(0x01,0x03,0x02,0x00,0x01,0x79,0x84);                                                                                                                                                                            role='MASTER'; e='OK';            fc=0x03; ex=$false},
  @{n='A5 FC16 req  addr=0x13EB qty=17';     f=@(0x01,0x10,0x13,0xEB,0x00,0x11,0x22,0x00,0x00,0x38,0x63,0x00,0x02,0x00,0x00,0x0C,0x07,0x14,0x15,0x00,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0x28,0x02,0x00,0x64,0x00,0x00,0x57,0x6E,0xFF,0xFF,0xFF,0xFF,0x00,0x00,0x7B,0x50); role='SLAVE';  e='OK';            fc=0x10; ex=$false},
  @{n='A6 FC16 resp addr=0x13EB qty=17';     f=@(0x01,0x10,0x13,0xEB,0x00,0x11,0x74,0xB5);                                                                                                                                                                       role='MASTER'; e='OK';            fc=0x10; ex=$false},
  @{n='B1 Exception FC03 / EX 0x02';         f=@(0x01,0x83,0x02,0xC0,0xF1);                                                                                                                                                                                     role='MASTER'; e='OK';            fc=0x03; ex=$true },
  @{n='B2 Exception FC16 / EX 0x06';         f=@(0x01,0x90,0x06,0xCC,0x02);                                                                                                                                                                                     role='MASTER'; e='OK';            fc=0x10; ex=$true },
  @{n='B3 Bad CRC';                          f=@(0x01,0x03,0x02,0x00,0x01,0x79,0x00);                                                                                                                                                                            role='MASTER'; e='BAD_CRC';       fc=0;    ex=$false},
  @{n='B4 Too short (3 bytes)';              f=@(0x01,0x03,0x00);                                                                                                                                                                                                role='SLAVE';  e='TOO_SHORT';     fc=0;    ex=$false},
  @{n='B5 FC03 req qty=0';                   f=@(0x01,0x03,0x00,0x00,0x00,0x00,0x45,0xCA);                                                                                                                                                                       role='SLAVE';  e='BAD_QUANTITY';  fc=0;    ex=$false},
  @{n='B6 FC03 resp BC mismatch';            f=@(0x01,0x03,0x04,0x00,0x01,0x99,0x85);                                                                                                                                                                            role='MASTER'; e='BAD_BYTECOUNT'; fc=0;    ex=$false},
  @{n='B7 FC06 write addr=1 val=0x1234';     f=@(0x01,0x06,0x00,0x01,0x12,0x34,0xD5,0x7D);                                                                                                                                                                       role='SLAVE';  e='OK';            fc=0x06; ex=$false},
  @{n='B8 Unknown FC 0x42';                  f=@(0x01,0x42,0xAA,0x90,0xDF);                                                                                                                                                                                     role='SLAVE';  e='UNKNOWN_FC';    fc=0;    ex=$false}
)

Write-Output "Modbus RTU decoder verification (PowerShell mirror)"
Write-Output "==================================================="
Write-Output ""
$pass=0; $fail=0; $idx=0
foreach ($v in $V) {
    $idx++
    $bytes = [byte[]]$v.f
    $hex   = ($bytes | ForEach-Object { '{0:X2}' -f $_ }) -join ' '
    Write-Output ("[{0,2}] {1}" -f $idx,$v.n)
    Write-Output ("    bytes ({0}): {1}" -f $bytes.Length,$hex)
    $r = DecodeFrame $bytes $v.role
    $line = "    => status={0}" -f $r.status
    if ($r.status -eq 'OK') {
        $kind = if ($r.is_response) {'RESPONSE'} else {'REQUEST'}
        $exTag = if ($r.is_exception) { '  [EXCEPTION]' } else { '' }
        $line += "  fc=0x{0:X2} ({1})  {2}{3}" -f $r.fc,(FcName $r.fc),$kind,$exTag
        Write-Output $line
        if ($r.details) { Write-Output ("           " + $r.details) }
    } else {
        Write-Output $line
    }
    $ok = ($r.status -eq $v.e)
    if ($ok -and $r.status -eq 'OK') {
        if ($r.fc -ne $v.fc) { $ok = $false }
        if ($r.is_exception -ne $v.ex) { $ok = $false }
    }
    if ($ok) { Write-Output "    PASS"; $pass++ } else { Write-Output ("    FAIL (expected {0})" -f $v.e); $fail++ }
    Write-Output ""
}
Write-Output "==================================================="
Write-Output ("Summary: {0} passed, {1} failed (of {2})" -f $pass,$fail,$V.Count)
exit $fail
