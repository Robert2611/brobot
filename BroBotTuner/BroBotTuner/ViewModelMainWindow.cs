using System.ComponentModel;
using System.Runtime.CompilerServices;

namespace BroBotTuner
{
    class ViewModelMainWindow : INotifyPropertyChanged
    {
        public event PropertyChangedEventHandler PropertyChanged;
        public void OnPropertyChanged([CallerMemberName]string propertyName = "")
        {
            PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(propertyName));
        }

        public BroBot BroBot { get; } = new BroBot();
        private string _PortName;
        public string PortName
        {
            get { return _PortName; }
            set
            {
                _PortName = value;
                OnPropertyChanged();
            }
        }
        public DelegateCommand CommandConnect => new DelegateCommand((o) =>
        {
            BroBot.Disconnect();
            BroBot.Connect(PortName);
            BroBot.F = 45;
            BroBot.Kp = BroBot.Kp;
            BroBot.Ki = BroBot.Ki;
            BroBot.Kd = BroBot.Kd;
            BroBot.Angle = BroBot.Angle;
        });

    }
}
