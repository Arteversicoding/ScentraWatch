# ============================================================================
#  convert_images.ps1  -  Ubah PNG desain -> array C LVGL (RGB565, byte-swap)
#  Output: scentra_images.c + scentra_images.h  (latar belakang tiap layar)
# ============================================================================
Add-Type -AssemblyName System.Drawing

$root   = "D:\01. Adam\03. Coding\TesterScentra"
$design = "$root\design"
$outC   = "$root\scentra_images.c"
$outH   = "$root\scentra_images.h"

# name, file, putih(=splash logo di latar putih), fit(=letterbox biar muat)
$items = @(
  @{ name="img_splash";        file="$design\Scentra Logo.png";   white=$true;  fit=$true  },
  @{ name="img_face_clock";    file="$design\face_clock.png";     white=$false; fit=$false },
  @{ name="img_face_hr";       file="$design\face_hr.png";        white=$false; fit=$false },
  @{ name="img_face_temp";     file="$design\face_temp.png";      white=$false; fit=$false },
  @{ name="img_face_activity"; file="$design\face_activity.png";  white=$false; fit=$false },
  @{ name="img_face_gsr";      file="$design\face_gsr.png";       white=$false; fit=$false }
)

$cb = New-Object System.Text.StringBuilder
$hb = New-Object System.Text.StringBuilder
[void]$cb.AppendLine("// Auto-generated oleh convert_images.ps1 - JANGAN diedit tangan")
[void]$cb.AppendLine('#include "lvgl.h"')
[void]$cb.AppendLine("")
[void]$hb.AppendLine("#ifndef SCENTRA_IMAGES_H")
[void]$hb.AppendLine("#define SCENTRA_IMAGES_H")
[void]$hb.AppendLine('#include "lvgl.h"')
[void]$hb.AppendLine("#ifdef __cplusplus")
[void]$hb.AppendLine('extern "C" {')
[void]$hb.AppendLine("#endif")

foreach ($it in $items) {
  if (-not (Test-Path $it.file)) { Write-Host ("LEWAT (tdk ada): " + $it.file); continue }

  $bmp = New-Object System.Drawing.Bitmap 240,240,([System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
  $g = [System.Drawing.Graphics]::FromImage($bmp)
  if ($it.white) { $g.Clear([System.Drawing.Color]::White) } else { $g.Clear([System.Drawing.Color]::Black) }
  $g.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic
  $src = [System.Drawing.Image]::FromFile($it.file)
  if ($it.fit) {
    $scale = [Math]::Min(220.0/$src.Width, 220.0/$src.Height)
    $w = [int]($src.Width*$scale); $h = [int]($src.Height*$scale)
    $x = [int]((240-$w)/2); $y = [int]((240-$h)/2)
    $g.DrawImage($src, $x, $y, $w, $h)
  } else {
    $g.DrawImage($src, 0, 0, 240, 240)
  }
  $src.Dispose(); $g.Dispose()

  $rect = New-Object System.Drawing.Rectangle 0,0,240,240
  $d = $bmp.LockBits($rect, [System.Drawing.Imaging.ImageLockMode]::ReadOnly, [System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
  $buf = New-Object byte[] ($d.Stride*240)
  [System.Runtime.InteropServices.Marshal]::Copy($d.Scan0, $buf, 0, $buf.Length)
  $bmp.UnlockBits($d); $stride = $d.Stride; $bmp.Dispose()

  $name = $it.name
  [void]$cb.AppendLine("static const uint8_t ${name}_map[] = {")
  $line = New-Object System.Text.StringBuilder
  for ($yy=0; $yy -lt 240; $yy++) {
    for ($xx=0; $xx -lt 240; $xx++) {
      $i = $yy*$stride + $xx*4
      $b = $buf[$i]; $gr = $buf[$i+1]; $r = $buf[$i+2]
      $v = ((($r -band 0xF8) -shl 8) -bor (($gr -band 0xFC) -shl 3) -bor ($b -shr 3))
      [void]$line.Append(("0x{0:X2},0x{1:X2}," -f (($v -shr 8) -band 0xFF), ($v -band 0xFF)))
    }
    [void]$cb.AppendLine($line.ToString()); $line.Clear() | Out-Null
  }
  [void]$cb.AppendLine("};")
  [void]$cb.AppendLine("const lv_img_dsc_t ${name} = {")
  [void]$cb.AppendLine("  .header.cf = LV_IMG_CF_TRUE_COLOR,")
  [void]$cb.AppendLine("  .header.always_zero = 0,")
  [void]$cb.AppendLine("  .header.reserved = 0,")
  [void]$cb.AppendLine("  .header.w = 240,")
  [void]$cb.AppendLine("  .header.h = 240,")
  [void]$cb.AppendLine("  .data_size = 240 * 240 * 2,")
  [void]$cb.AppendLine("  .data = ${name}_map,")
  [void]$cb.AppendLine("};")
  [void]$cb.AppendLine("")
  [void]$hb.AppendLine("extern const lv_img_dsc_t ${name};")
  Write-Host ("OK: " + $name)
}

[void]$hb.AppendLine("#ifdef __cplusplus")
[void]$hb.AppendLine("}")
[void]$hb.AppendLine("#endif")
[void]$hb.AppendLine("#endif")

[System.IO.File]::WriteAllText($outC, $cb.ToString(), (New-Object System.Text.UTF8Encoding $false))
[System.IO.File]::WriteAllText($outH, $hb.ToString(), (New-Object System.Text.UTF8Encoding $false))
Write-Host ("SELESAI -> scentra_images.c (" + [int]((Get-Item $outC).Length/1024) + " KB)")
