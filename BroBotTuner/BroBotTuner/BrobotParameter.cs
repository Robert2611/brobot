
using System.ComponentModel;
using System.Runtime.CompilerServices;

namespace BroBotTuner
{
    public class BrobotParameter : INotifyPropertyChanged
    {
        public event PropertyChangedEventHandler PropertyChanged;
        public void OnPropertyChanged([CallerMemberName]string propertyName = "")
        {
            PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(propertyName));
        }

        public BrobotParameter(string name, string visible_name, double min, double max)
        {
            Name = name;
            Min = min;
            Max = max;
            VisibleName = visible_name;
        }

        private string _Name;
        public string Name
        {
            get { return _Name; }
            set
            {
                _Name = value;
                OnPropertyChanged();
            }
        }


        private string _VisibleName;
        public string VisibleName
        {
            get { return _VisibleName; }
            set
            {
                _VisibleName = value;
                OnPropertyChanged();
            }
        }


        private double _Value;
        public double Value
        {
            get { return _Value; }
            set
            {
                _Value = value;
                OnPropertyChanged();
            }
        }


        private double _Min;
        public double Min
        {
            get { return _Min; }
            set
            {
                _Min = value;
                OnPropertyChanged();
            }
        }


        private double _Max;
        public double Max
        {
            get { return _Max; }
            set
            {
                _Max = value;
                OnPropertyChanged();

            }
        }

    }
}
