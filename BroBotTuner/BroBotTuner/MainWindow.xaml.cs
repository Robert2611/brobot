using System.Globalization;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Data;

namespace BroBotTuner
{
    /// <summary>
    /// Interaktionslogik für MainWindow.xaml
    /// </summary>
    public partial class MainWindow : Window
    {
        public MainWindow()
        {
            InitializeComponent();
        }

        private void TextBox_KeyDown(object sender, System.Windows.Input.KeyEventArgs e)
        {
            if (e.Key == System.Windows.Input.Key.Enter)
            {
                UpdateByTextbox(sender as TextBox);
            }
        }

        private void TextBox_LostFocus(object sender, RoutedEventArgs e)
        {
            UpdateByTextbox(sender as TextBox);
        }

        void UpdateByTextbox(TextBox tb)
        {
            BrobotParameter parameter = tb.DataContext as BrobotParameter;
            if (double.TryParse(tb.Text, NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double value))
            {
                (DataContext as ViewModelMainWindow).BroBot.SetParameter(parameter, value);
            }
        }

        private void Slider_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            Slider s = sender as Slider;
            BrobotParameter parameter = s.DataContext as BrobotParameter;
            (DataContext as ViewModelMainWindow).BroBot.SetParameter(parameter, s.Value);
        }
    }
}
