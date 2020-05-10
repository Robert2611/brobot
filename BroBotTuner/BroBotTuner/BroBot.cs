using System;
using System.Collections.Generic;
using System.Collections.ObjectModel;
using System.ComponentModel;
using System.Diagnostics;
using System.IO.Ports;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Text.RegularExpressions;
using System.Windows.Documents;

namespace BroBotTuner
{
    public class BroBot : INotifyPropertyChanged
    {
        public static IFormatProvider Format = System.Globalization.CultureInfo.InvariantCulture;
        SerialPort Port;
        public bool IsConnected => Port?.IsOpen == true;

        public event PropertyChangedEventHandler PropertyChanged;
        public void OnPropertyChanged([CallerMemberName]string propertyName = "")
        {
            PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(propertyName));
        }
        private string InputBuffer;

        public ReadOnlyCollection<BrobotParameter> Parameters { get; } = new ReadOnlyCollection<BrobotParameter>(
            new BrobotParameter[]{
                new BrobotParameter("v_set","Speed Setpoint",-5,5),
                new BrobotParameter("v_kp","Speed Kp",0,100),
                new BrobotParameter("v_ki","Speed Ki",0,100),
                new BrobotParameter("v_kd","Speed Kd",0,100),
                new BrobotParameter("v_imax","Speed Imax",-5,5),
                new BrobotParameter("a_set","Angle Setpoint",-5,5),
                new BrobotParameter("a_kp","Angle Kp",0,100),
                new BrobotParameter("a_ki","Angle Ki",0,100),
                new BrobotParameter("a_kd","Angle Kd",0,100),
                new BrobotParameter("a_imax","Angle Imax",-5,5),
                new BrobotParameter("a_f","Angle Cuttof Frequency",1,100),
            }
        );

        public void Connect(string port)
        {
            if (IsConnected)
                return;
            try
            {
                Port = new SerialPort(port)
                {
                    ReadTimeout = 1000,
                    WriteTimeout = 1000,
                    NewLine = "\r\n"
                };
                Port.DataReceived += ComPort_DataReceived;
                Port.Open();
            }
            catch (Exception ex)
            {
                if (Port != null)
                    Port.Close();
                throw ex;
            }
        }
        public void Disconnect()
        {
            if (Port == null || !Port.IsOpen)
                return;
            Port.Close();
            Port = null;
        }

        public void SetParameter(BrobotParameter parameter, double value)
        {
            if (Port == null || !Port.IsOpen)
                return;
            try
            {
                Port.ReadExisting();
                Port.WriteLine(string.Format(Format, "{0} {1}", parameter.Name, value));
            }
            catch (InvalidOperationException)
            {
                OnPropertyChanged(nameof(IsConnected));
                return;
            }
            catch (TimeoutException)
            {
                OnPropertyChanged(nameof(IsConnected));
                return;
            }
        }

        private void ParseLine(string line)
        {
            Regex r = new Regex(@"(?<parameter>.*)\t(?<value>-?\d+(\.\d+(e\d+)?)?)$");
            Match m = r.Match(line);
            if (m?.Success == true)
            {
                foreach (BrobotParameter parameter in Parameters)
                {
                    //update the value of parameter with the same name
                    if (m.Groups["parameter"].Value == parameter.Name)
                    {
                        parameter.Value = double.Parse(m.Groups["value"].Value,System.Globalization.CultureInfo.InvariantCulture);
                    }
                }
            }
        }

        private void ComPort_DataReceived(object sender, SerialDataReceivedEventArgs e)
        {
            InputBuffer += Port.ReadExisting();
            string[] lines = InputBuffer.Split(new[] { "\r\n", "\r", "\n" }, System.StringSplitOptions.None);
            for (int i = 0; i < lines.Length; i++)
            {
                string line = lines[i];
                if (i == lines.Length - 1)
                {
                    //if the input line has no line ending, it will be interpreted in the next call
                    if (line.EndsWith("\n") || line.EndsWith("\r"))
                        InputBuffer = "";
                    else
                    {
                        InputBuffer = line;
                        break;
                    }
                }
                ParseLine(line);
            }
        }

    }
}
