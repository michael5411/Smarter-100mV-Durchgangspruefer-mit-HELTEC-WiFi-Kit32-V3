# Smarter-100mV-Durchgangspruefer-mit-HELTEC-WiFi-Kit32-V3

Wenn du mit einem konventionellen Durchgangsprüfer auf bestückten Platinen messen willst, vergiss die pn-Übergänge, kleinen Widerstände und Elkos nicht. Du bekommst an vielen Stellen "Durchgang" (Kurzschluss?) angezeigt - aber da ist gar keine Verbindung. Sondern nur z.B. ein pn-Übergang, der mit einer Prüfspannung > 0,3 ... 0,7 V (meistens werden 3 V - 12 V genutzt), einen Durchgang anzeigt. Und der gesuchte Fehler bleibt im Dunkeln.

Der smarte 100 mV - Durchgangsprüfer arbeitet mit 100 mV und fällt auf pn-Übergänge nicht herein. Dann bei dieser Prüfspannung werden metallische Verbindungen problemlos erkannt. Durch pn-Übergänge fließen aber nur noch Picoampere.

**Die Schaltung**
Ist schnell erklärt: Der Spannungsteiler am Eingang lässt genau 10mA durch R3 fließen. Somit stehen an den Prüfklemmen K1 exakt 100mV an.

Der nachfolgende OpAmp MCP6002 verstärkt diese Spannung. Deine Aufgabe ist ein einmaliger Abgleich. Du misst zwischen Pin 1 des MCP6002 und Gnd mit einem Multimeter und stellst R6 (das kleine Trimmpoti) auf möglichst exakt 3V ein. Fertig!

**Die CPU: HELTEC WiFi Kit32 V3**
Wichtig: Es muss ein V3 sein. Seine älteren Schwestern haben andere Pinbelegung. Also schau bitte genau hin.

Beim Flashen empfehle ich darauf zu achten, dass der Serial-Chip des Boards ein CP2102 ist. Durch brauchst also den korrekten Treiber auf deinem Rechner. Inzwischen ist der Treiber zum Standard geworden. Wenn es nicht klappt, suche an dieser Stelle.

Wenn dein Board beim Einschalten bereits mit einem werksseitig installierten Sketch starten, dann wähle fürs Flashen die IDE-Option: Erase All Flash Before Sketch Upload: Enabled 

Stelle diese Option nach erfolgreichem Flashen wieder auf "Disabled" zurück.

**Bedienung:**
Alle Funktionen werden mit den Tasten ENTER und SELECT bedient:
Um das Menü auf zu rufen, drückst du ENTER für ca. 5s. 

Der aktuelle Menüpunkt wird mit einem „>“-Symbol markiert. Drückst du jetzt ENTER, so gelangst du in das jeweilige Submenü.

_Sound ON/OFF_
Erster Menüpunkt. ENTER drücken und es erscheint die Auswahl: > ON   OFF

Mit der SELECT-Taste wählst du die gewünschte Funktion aus und drückst danach ENTER.

_Set limits_
Nach der Auswahl kannst du die Limits setzen, also die Widerstandswerte, ab denen sich die Signatur des Pieptones ändern soll: >  limit 1
   limit 2
   limit 3  Lege an die Klemmen K1 einen Widerstand des gewünschten Wertes an und drücke die ENTER-Taste.

_Calibration_
Nach Auswahl dieser Funktion kannst du zwischen den beiden  Kalibriermethoden wählen: > Quick (5 Punkte = Stützstellen)
   Full (15 Punkte = Stützstellen); maximale Genauigkeit  Drückst du die ENTER-Taste, dann zeigt das Display, welcher Widerstand nun angeschlossen werden soll. Du legst den Widerstand an und drückst ENTER. Das Gerät speichert den zugehörigen Wert.

_Reset default_
Setzt das Gerät auf die Defaultwerte zurück.

_Power off_
Schickt das Gerät in den Deep-Sleep Modus.

_Zurück_
Rückkehr in den Messbetrieb.
