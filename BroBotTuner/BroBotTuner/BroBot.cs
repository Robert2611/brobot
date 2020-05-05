using System;
using System.ComponentModel;
using System.Diagnostics;
using System.IO.Ports;
using System.Runtime.CompilerServices;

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

        private double _Kp;
        public double Kp
        {
            get { return _Kp; }
            set
            {
                _Kp = value;
                Send("kp", (float)Kp);
                OnPropertyChanged();
            }
        }
        private double _Ki;
        public double Ki
        {
            get { return _Ki; }
            set
            {
                _Ki = value;
                Send("ki", (float)Ki);
                OnPropertyChanged();
            }
        }
        private double _Kd;
        public double Kd
        {
            get { return _Kd; }
            set
            {
                _Kd = value;
                Send("kd", (float)Kd);
                OnPropertyChanged();
            }
        }
        private double _F;
        public double F
        {
            get { return _F; }
            set
            {
                _F = value;
                Send("f", (float)F);
                OnPropertyChanged();
            }
        }
        private double _Angle;
        public double Angle
        {
            get { return _Angle; }
            set
            {
                _Angle = value;
                Send("a", (float)Angle);
                OnPropertyChanged();
            }
        }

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
            if (Port ==null || !Port.IsOpen)
                return;
            Port.Close();
            Port = null;
        }

        private string Send(string parameter, float value)
        {
            if (Port == null || !Port.IsOpen)
                return null;
            try
            {
                Port.ReadExisting();
                Port.WriteLine(string.Format(Format, "{0} {1}", parameter, value));
                string result = Port.ReadLine();
                Debug.WriteLine(result);
                return result;
            }
            catch (InvalidOperationException)
            {
                OnPropertyChanged(nameof(IsConnected));
                return null;
            }
            catch (TimeoutException)
            {
                OnPropertyChanged(nameof(IsConnected));
                return null;
            }
        }

    }
}
