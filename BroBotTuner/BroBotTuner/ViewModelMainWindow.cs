using System;
using System.ComponentModel;
using System.Runtime.CompilerServices;
using System.Windows;

namespace BroBotTuner
{
    class ViewModelMainWindow : INotifyPropertyChanged
    {
        public event PropertyChangedEventHandler PropertyChanged;
        public void OnPropertyChanged([CallerMemberName]string propertyName = "")
        {
            PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(propertyName));
        }

        public ViewModelMainWindow()
        {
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
            try
            {
                BroBot.Disconnect();
                BroBot.Connect(PortName);
            }
            catch(Exception ex)
            {
                MessageBox.Show(ex.Message);
            }
        });
    }
}
