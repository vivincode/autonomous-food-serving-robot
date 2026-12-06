# Laptop Network Setup (Windows 11 + USB Tethering + Robot WiFi)

Goal: keep internet access via phone USB tethering while connected to the robot's WiFi access point (`192.168.4.1`) for dashboard control and live log collection.

## Steps (Administrator PowerShell — verify adapter names first)
1. List network adapters:
   ```powershell
   Get-NetAdapter
   ```
2. Set a lower interface metric on the USB tether adapter and a higher metric on `Wi-Fi`:
   ```powershell
   Set-NetIPInterface -InterfaceAlias "<tether adapter>" -InterfaceMetric 5
   Set-NetIPInterface -InterfaceAlias "Wi-Fi" -InterfaceMetric 500
   ```
   *(You can also set this in Adapter Properties -> IPv4 -> Advanced -> untick Automatic metric.)*
3. Verify routing and reachability:
   ```powershell
   Get-NetRoute -DestinationPrefix 0.0.0.0/0
   ping 192.168.4.1
   ping 8.8.8.8
   ```
4. **Undo later:** re-enable Automatic metric in IPv4 Advanced properties or run:
   ```powershell
   Set-NetIPInterface -InterfaceAlias "<tether adapter>" -AutomaticMetric Enabled
   Set-NetIPInterface -InterfaceAlias "Wi-Fi" -AutomaticMetric Enabled
   ```
   *(A higher Wi-Fi metric does not prevent Wi-Fi from working when it is the only active connection.)*
