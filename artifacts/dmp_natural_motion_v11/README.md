# V11 – två simuleringar med samma hand och kopp

Dubbelklicka på V11.command för livekörning med uppgiftsmål. Mellanslag pausar, R startar om och Q avslutar. Kommandona nedan körs från projektroten.

- `bash V11.command --direct --live` visar den sammanhängande DMP-banan utan programmerade koppositioner.
- `bash V11.command --direct` mäter samma försök och returnerar status 1 när det misslyckas.
- `bash V11.command --video` skapar film av den målstyrda körningen.
- `PYTHONPATH=src python -m aurora.simulation.dmp.v11_train` tränar om med projektets Python och originalarkiven på skrivbordet. Modell och träningsrapport skrivs över.

## Två olika hypoteser

Direktläget lär sig förflyttning i XYZ och en gemensam fingerkurva från medianen av 245 tidsjusterade träningsförsök. Fingervärdet kommer från kamerans MCP-vinklar utom tummen. Värdet omvandlas till en förenklad handstängning. Handledsrotationen hålls på 90 grader. IK, antagen kamerariktning och handens ledmappning behövs fortfarande. Detta försök missade koppen.

I målstyrt läge tränas sju skalära DMP:er på normaliserad rörelseprogression. Varje segment måste visa minst 1 cm rörelse i avsedd riktning eller 5 graders fingerförändring. Se training.json för antal. Segmenten kommer från olika försök och kan överlappa. Faserna är uppskattade från handledens rörelse, inte manuellt verifierade grepp. Medianprofilen görs monoton, filtreras och får 10 procent vila i vardera änden före anpassning. Den normaliserade DMP-utgången interpoleras till fysikstegen. Ingen minimum-jerk-profil blandas in.

Fasordning, rörelseomfång, tempo, IK-mål, greppstyrka, lyfthöjd 8,5 cm och återgång till start är programmerade. Friktion 1,5 per yta och fingergräns 0,18 Nm är simuleringsantaganden. Ingen fastsättning av koppen. Resultaten gäller en känd scen, inte generalisering till nya människor eller fysisk hårdvara.

## Resultatfiler

Mapparna direct och cup innehåller separata mätloggar. Äldre mätningar gäller den dåvarande startställningen. Kör validate.py från projektroten med PYTHONPATH=src för att upprepa de sex simuleringarna. Modellen använder utökade ledgränser för simulering.
