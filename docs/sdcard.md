# File transfer from robot controller sdcard

Powershell

list files:
- adb shell "ls /sdcard/name-of-dir/*.csv"

copy files:
- adb pull does not support wildcards like *.csv directly because ADB looks for a literal file named *.csv on your Android device.
- instead use ForEach loop
- adb shell "ls /sdcard/name-of-dir/*.csv" | ForEach-Object { adb pull $_.Trim() "C:\Destination" }

(Note: .Trim() is required in PowerShell because adb shell outputs hidden carriage return characters at the end of each line that will otherwise break the path).

copy folder:
adb pull /sdcard/name-of-dir "C:\Destination"
