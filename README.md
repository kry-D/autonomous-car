# autonomous-car
פרוייקט בקורס פיתוח תוכנה עבור רכב אוטונומי אינטליגנטי
דניאל קריידרמן 324533140
## Linux

נדרשת סביבת ROS 2 Humble עם Gazebo Fortress, ‏RViz2 ו־`ros_gz_bridge`, או סביבת Distrobox מוכנה בשם `ros2-humble`.

cd 'מיקום התקייה'

  AUTOCAR_RVIZ=1 bash run-demo.sh mission --wait

## macOS

bash Start-Mac.command


## פקודות בזמן ההדגמה

הקלידו בטרמינל ולחצו Enter.

| פקודה | פעולה |
| `gol` | התחלת נסיעה עם פנייה שמאלה בצומת |
| `gor` | התחלת נסיעה עם פנייה ימינה בצומת |
| `restart` | החזרת הרכב לנקודת ההתחלה |
| `quit` | סיום ההדגמה |
