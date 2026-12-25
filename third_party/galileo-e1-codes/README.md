# Galileo E1 primary codes

The spreading codes of the Galileo Open Service signals E1-B and E1-C, used by
`gnss signal-sim --galileo` and `gnss signal-rx --galileo`. They are memory
codes: no formula makes them, so the table has to be here.

**These data are not under the MIT License of this repository.** They are
technical data of the OS SIS ICD, © European Union, used under the terms in
[`TERMS.txt`](TERMS.txt): free of charge, for software that uses the Galileo
open signal, with the source named, and *not transferable or licensable* to
others. Whoever builds on them does so under the same terms, directly from the
European Union. Read them before you redistribute this directory.

The European Union has not developed, approved or endorsed libgnss++.

## Provenance

- **Source:** European GNSS (Galileo) Open Service Signal-In-Space Interface
  Control Document (OS SIS ICD), Issue 2.0, January 2021, Annex C: the text
  files attached to the
  [PDF](https://www.gsc-europa.eu/sites/default/files/sites/all/files/Galileo_OS_SIS_ICD_v2.0.pdf)
  of the European GNSS Service Centre.
  - `C7_E1B.txt`, SHA-256 `26ce97a6a76b579f003f2ad6cbd7715c32768c1cb25afcfa9af38c30fe0a0df2`
  - `C8_E1C.txt`, SHA-256 `4151184f12d536ba0fedccb041406ff5480ce4e919547c94196bad3f1a5b0875`
- **`galileo_e1_codes.inc`:** the codes 1–36 (one per satellite, SVID 1–36) of
  those files as C++ strings. The hexadecimal digits are unchanged; the codes
  37–50, which no satellite uses, are left out.
- **`TERMS.txt`:** the text of "Terms of Use and Disclaimers" and of Annex H,
  "Authorisation Concerning the OS SIS ICD IPRs", of the current
  [Issue 2.1](https://www.gsc-europa.eu/sites/default/files/sites/all/files/Galileo_OS_SIS_ICD_v2.1.pdf),
  November 2023, taken from the PDF with its page footers. Only blank space
  differs.
