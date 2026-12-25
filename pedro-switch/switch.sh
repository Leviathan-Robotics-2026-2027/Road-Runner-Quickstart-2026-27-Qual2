#!/bin/bash
# switches the code from road runner to pedro pathing 3.0
# run from anywhere: bash pedro-switch/switch.sh
set -e
cd "$(dirname "$0")/.."
TC=TeamCode/src/main/java/org/firstinspires/ftc/teamcode

# gradle: swap road runner for pedro, bump sloth to the version pedro needs
python3 - <<'PY'
p = 'TeamCode/build.gradle'
s = open(p).read()
start = s.index('    implementation("com.acmerobotics.roadrunner:ftc')
end = s.index('    implementation "com.acmerobotics.slothboard')
s = s[:start] + "    implementation 'com.pedropathing:revhub:3.0.2'\n    implementation 'com.pedropathing:tuning:1.0.3'\n\n" + s[end:]
s = s.replace("dev.frozenmilk:Load:0.2.4", "dev.frozenmilk:Load:0.3.2")
s = s.replace("dev.frozenmilk.sinister:Sloth:0.2.4", "dev.frozenmilk.sinister:Sloth:0.3.2")
s = s.replace("slothboard:dashboard:0.2.4+0.5.1", "slothboard:dashboard:0.3.2+0.6.0")
open(p, 'w').write(s)
PY

# remove road runner files
git rm -q -r --ignore-unmatch $TC/Drawing.java $TC/Localizer.java $TC/MecanumDrive.java \
  $TC/OTOSLocalizer.java $TC/PinpointLocalizer.java $TC/TankDrive.java \
  $TC/ThreeDeadWheelLocalizer.java $TC/TwoDeadWheelLocalizer.java $TC/Messages $TC/Tuning
rm -rf $TC/Drawing.java $TC/Localizer.java $TC/MecanumDrive.java $TC/OTOSLocalizer.java \
  $TC/PinpointLocalizer.java $TC/TankDrive.java $TC/ThreeDeadWheelLocalizer.java \
  $TC/TwoDeadWheelLocalizer.java $TC/Messages $TC/Tuning

# add pedro config and tuners
cp -r pedro-switch/pedro $TC/

# turret: road runner pose types to pedro ones
perl -pi -e '
  s/import com\.acmerobotics\.roadrunner\.Pose2d;/import com.pedropathing.math.Pose;/;
  s/import com\.acmerobotics\.roadrunner\.PoseVelocity2d;/import com.pedropathing.math.Twist;/;
  s/\bPoseVelocity2d\b/Twist/g; s/\bPose2d\b/Pose/g;
  s/\.position\.x/.x()/g; s/\.position\.y/.y()/g; s/\.heading\.toDouble\(\)/.heading()/g;
  s/robotVel\.angVel/robotVel.omega/g; s/robotVel\.linearVel\.x/robotVel.vx/g; s/robotVel\.linearVel\.y/robotVel.vy/g;
  s|same coordinates as road runner|field center is 0,0, same as the follower pose|;
' $TC/ProgrammingBoards/Turret.java

# anything still using road runner gets listed here
if grep -rln "roadrunner\|MecanumDrive" $TC; then
  echo "^ these files still use road runner, fix them before building"
else
  echo "switched to pedro, no road runner left"
fi
