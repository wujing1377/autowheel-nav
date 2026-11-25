param(
    [string]$N10Port = 'COM3',
    [string]$ImuPort = 'COM4',
    [string]$GnssPort = 'COM5',
    [switch]$StopOnStdinClose
)
$ErrorActionPreference = 'Stop'
$code = @"
using System;
using System.IO;
using System.IO.Ports;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Threading.Tasks;

public class SerialTcpBridge
{
    public static void StopWhenOwnerLeaves(CancellationTokenSource stop)
    {
        Task.Run(() =>
        {
            try { Console.OpenStandardInput().ReadByte(); }
            catch (IOException) { }
            finally { stop.Cancel(); }
        });
    }

    public static Task Start(string port, int baud, int tcpPort, CancellationToken ct)
    {
        return Task.Run(() =>
        {
            var listener = new TcpListener(IPAddress.Loopback, tcpPort);
            listener.Start();
            Console.WriteLine("[Bridge] " + port + " @ " + baud + " -> TCP 127.0.0.1:" + tcpPort);
            int failures = 0;
            try
            {
                while (!ct.IsCancellationRequested)
                {
                    try
                    {
                        using (var serial = new SerialPort(port, baud, Parity.None, 8, StopBits.One))
                        {
                            serial.DtrEnable = true;
                            serial.RtsEnable = true;
                            serial.ReadTimeout = 100;
                            serial.WriteTimeout = 2000;
                            serial.ReadBufferSize = 65536;
                            serial.Open();
                            while (!ct.IsCancellationRequested)
                            {
                                if (!listener.Pending()) { Thread.Sleep(50); continue; }
                                using (var client = listener.AcceptTcpClient())
                                {
                                    client.NoDelay = true;
                                    client.SendTimeout = 2000;
                                    serial.DiscardInBuffer();
                                    var stream = client.GetStream();
                                    var buffer = new byte[4096];
                                    var commands = new byte[4096];
                                    Console.WriteLine("[Bridge] " + port + " ROS adapter connected (bidirectional)");
                                    try
                                    {
                                        while (!ct.IsCancellationRequested)
                                        {
                                            if (client.Client.Poll(0, SelectMode.SelectRead))
                                            {
                                                int received = stream.Read(commands, 0, commands.Length);
                                                if (received == 0) break;
                                                serial.Write(commands, 0, received);
                                            }
                                            int count = 0;
                                            try { count = serial.Read(buffer, 0, buffer.Length); }
                                            catch (TimeoutException) { }
                                            if (count > 0)
                                            {
                                                stream.Write(buffer, 0, count);
                                                failures = 0;
                                            }
                                        }
                                    }
                                    catch (IOException)
                                    {
                                        if (!serial.IsOpen) throw;
                                        Console.WriteLine("[Bridge] " + port + " client disconnected");
                                    }
                                    catch (SocketException)
                                    {
                                        Console.WriteLine("[Bridge] " + port + " client disconnected");
                                    }
                                }
                            }
                        }
                    }
                    catch (Exception ex)
                    {
                        failures++;
                        Console.WriteLine("[Bridge] " + port + " error " + failures + "/5: " + ex.Message);
                        if (failures >= 5) throw;
                        ct.WaitHandle.WaitOne(1000);
                    }
                }
            }
            finally { listener.Stop(); }
        });
    }
}
"@
Add-Type -TypeDefinition $code
$cts = New-Object System.Threading.CancellationTokenSource
if ($StopOnStdinClose) { [SerialTcpBridge]::StopWhenOwnerLeaves($cts) }
$tasks = @(
    if ($N10Port -ne '-') { [SerialTcpBridge]::Start($N10Port, 230400, 17003, $cts.Token) }
    if ($ImuPort -ne '-') { [SerialTcpBridge]::Start($ImuPort, 460800, 17004, $cts.Token) }
    if ($GnssPort -ne '-') { [SerialTcpBridge]::Start($GnssPort, 9600, 17005, $cts.Token) }
)
try {
    while (-not $cts.IsCancellationRequested) {
        foreach ($task in $tasks) {
            if ($task.IsFaulted) { throw $task.Exception }
        }
        Start-Sleep -Milliseconds 200
    }
} finally {
    $cts.Cancel()
    [System.Threading.Tasks.Task]::WaitAll($tasks, 3000) | Out-Null
    $cts.Dispose()
}
