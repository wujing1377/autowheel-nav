param(
    [Parameter(Mandatory = $true)]
    [string]$Port,
    [ValidateRange(1, 65535)]
    [int]$TcpPort = 17006,
    [switch]$StopOnStdinClose
)

$ErrorActionPreference = 'Stop'
$code = @'
using System;
using System.IO;
using System.IO.Ports;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using System.Threading.Tasks;

public static class BaseSerialBridge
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

    public static Task Start(string port, int tcpPort, CancellationToken stop)
    {
        return Task.Run(() => Run(port, tcpPort, stop));
    }

    private static void Run(string port, int tcpPort, CancellationToken stop)
    {
        var listener = new TcpListener(IPAddress.Loopback, tcpPort);
        listener.Start();
        Console.WriteLine("{0} @ 115200 <-> 127.0.0.1:{1}", port, tcpPort);
        try
        {
            while (!stop.IsCancellationRequested)
            {
                if (!listener.Pending())
                {
                    stop.WaitHandle.WaitOne(20);
                    continue;
                }
                using (var client = listener.AcceptTcpClient())
                {
                    try { Forward(port, client, stop); }
                    catch (IOException error)
                    {
                        if (!stop.IsCancellationRequested)
                            Console.Error.WriteLine(error.Message);
                    }
                    catch (UnauthorizedAccessException error) { Console.Error.WriteLine(error.Message); }
                    catch (TimeoutException error) { Console.Error.WriteLine(error.Message); }
                    catch (InvalidOperationException error)
                    {
                        if (!stop.IsCancellationRequested)
                            Console.Error.WriteLine(error.Message);
                    }
                }
            }
        }
        finally { listener.Stop(); }
    }

    private static void Forward(string port, TcpClient client, CancellationToken shutdown)
    {
        client.NoDelay = true;
        client.SendTimeout = 150;
        using (var serial = new SerialPort(port, 115200, Parity.None, 8, StopBits.One))
        using (var stop = CancellationTokenSource.CreateLinkedTokenSource(shutdown))
        using (stop.Token.Register(client.Close))
        {
            serial.Handshake = Handshake.None;
            serial.DtrEnable = false;
            serial.RtsEnable = false;
            serial.ReadTimeout = 20;
            serial.WriteTimeout = 100;
            serial.Open();
            serial.DiscardInBuffer();
            var network = client.GetStream();
            var receive = Task.Run(() =>
            {
                var status = new byte[256];
                try
                {
                    while (!stop.IsCancellationRequested)
                    {
                        int count;
                        try { count = serial.Read(status, 0, status.Length); }
                        catch (TimeoutException) { continue; }
                        if (count > 0)
                            network.Write(status, 0, count);
                    }
                }
                catch (IOException error)
                {
                    if (!stop.IsCancellationRequested)
                        Console.Error.WriteLine(error.Message);
                }
                finally { client.Close(); }
            });
            try
            {
                var commands = new byte[256];
                int count;
                while ((count = network.Read(commands, 0, commands.Length)) != 0)
                    serial.Write(commands, 0, count);
            }
            finally
            {
                stop.Cancel();
                receive.GetAwaiter().GetResult();
            }
        }
    }
}
'@

if ($PSEdition -eq 'Core') {
    $references = @(
        'System.Runtime'
        'System.Console'
        'System.ComponentModel.Primitives'
        'System.Net.Primitives'
        'System.Net.Sockets'
        'System.Threading'
        'System.Threading.Tasks'
        (Join-Path $PSHOME 'System.IO.Ports.dll')
    )
    Add-Type -TypeDefinition $code -ReferencedAssemblies $references
} else {
    Add-Type -TypeDefinition $code
}
$stop = New-Object System.Threading.CancellationTokenSource
try {
    if ($StopOnStdinClose) { [BaseSerialBridge]::StopWhenOwnerLeaves($stop) }
    $bridge = [BaseSerialBridge]::Start($Port, $TcpPort, $stop.Token)
    while (-not $bridge.IsCompleted) {
        Start-Sleep -Milliseconds 100
    }
    $bridge.GetAwaiter().GetResult()
} finally {
    $stop.Cancel()
    if ($null -eq $bridge -or $bridge.IsCompleted -or $bridge.Wait(1000)) {
        $stop.Dispose()
    }
}
